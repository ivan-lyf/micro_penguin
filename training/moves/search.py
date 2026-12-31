"""Finds a move as a short list of poses, by trial and error (cross-entropy search).

A try is a list of poses, each held for a time. Hundreds are simulated on randomly different penguins,
the best are kept, and new ones are drawn around them. The result is small enough to read.
"""
import os

import mujoco
import numpy as np
from mujoco import rollout

from robot import JOINTS, Design, build, randomized

FOOT_MIN = float(os.environ.get("FOOT_MIN", -68))    # degrees
NJ = len(JOINTS)
JROLL, JPITCH, JANK, FL = (0, 3), (1, 4), (2, 5), (7, 8)
STAND = np.zeros(NJ)
STAND[list(JANK)] = np.radians(-5)
SETTLE = {"back": (0, -90), "front": (0, 90), "left": (-90, 0), "right": (90, 0), "stand": (0, 0), "sit": (0, 0)}


def pose(pitch=0, ankle=0, flipper=0, roll=0):
    """Degrees, the same for both legs. Roll moves both feet outward."""
    p = np.zeros(NJ)
    p[[0, 3]], p[[1, 4]], p[[2, 5]], p[[7, 8]] = (roll, -roll), pitch, ankle, flipper
    return np.radians(p)


class Bench:
    def __init__(self, d: Design, robots=1, seed=0, dt=0.004, symmetric=True):
        self.d, self.dt, self.sym, self.base = d, dt, symmetric, build(d, dt)
        self.models = [self.base] if robots == 1 else randomized(d, robots, seed, dt, self.base)
        m = self.base
        self.lo, self.hi = m.actuator_trnid[:, 0], None
        ids = m.actuator_trnid[:, 0]
        self.lo, self.hi = m.jnt_range[ids, 0].copy(), m.jnt_range[ids, 1].copy()
        self.qadr, self.vadr = m.jnt_qposadr[ids], m.jnt_dofadr[ids]
        self.nq, self.nv = m.nq, m.nv
        self.threads = int(os.environ.get("THREADS", os.cpu_count()))
        self.pool = rollout.Rollout(nthread=self.threads)
        self.data = [mujoco.MjData(m) for _ in range(self.threads)]
        self.size = mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS)
        self.free = 4 if symmetric else 9
        self.rng = np.random.default_rng(seed)

    # poses <-> numbers in -1..1
    def decode(self, x):
        x = np.clip(x, -1, 1)
        full = np.zeros((*x.shape[:-1], NJ))
        if self.sym:   # flippers, hip roll, hip pitch, ankle
            full[..., 7], full[..., 8] = x[..., 0], x[..., 0]
            full[..., 0], full[..., 3] = x[..., 1], -x[..., 1]
            full[..., 1], full[..., 4], full[..., 2], full[..., 5] = x[..., 2], x[..., 2], x[..., 3], x[..., 3]
        else:
            full[..., [7, 8, 6, 0, 1, 2, 3, 4, 5]] = x
        out = self.lo + (full + 1) / 2 * (self.hi - self.lo)
        if self.sym:
            out[..., 6] = 0
        return self.clear_of_body(out)

    def clear_of_body(self, P):
        """The robot's rule: hip pitch plus ankle stays between -68 and 50 degrees, so toes miss the belly and heels the back."""
        for hip, ankle in zip(JPITCH, JANK):
            total = P[..., hip] + P[..., ankle]
            P[..., ankle] = np.clip(P[..., ankle] + np.clip(total, *np.radians([FOOT_MIN, 50])) - total, self.lo[ankle], self.hi[ankle])
        return P

    def encode(self, p):
        x = 2 * (np.clip(p, self.lo, self.hi) - self.lo) / (self.hi - self.lo) - 1
        return x[..., [7, 0, 1, 2]] if self.sym else x[..., [7, 8, 6, 0, 1, 2, 3, 4, 5]]

    def controls(self, poses, T, start, hold, rate=6.0, delay=0.0):
        """Glide from pose to pose at no more than rate rad/s, updating the servos 50 times a second."""
        n, k, _ = poses.shape
        tick = round(0.02 / self.dt)
        ticks = int(np.ceil((T.sum(1).max() + hold) / 0.02))
        ends, now, out = np.cumsum(T, 1), np.broadcast_to(start, (n, NJ)).copy(), []
        for i in range(ticks):
            idx = np.minimum((i * .02 >= ends).sum(1), k - 1)
            now += np.clip(poses[np.arange(n), idx] - now, -rate * .02, rate * .02)
            out.append(now.copy())
        c = np.repeat(np.stack(out, 1), tick, 1)
        late = np.broadcast_to(np.round(np.asarray(delay) / self.dt).astype(int), n)
        if late.any():
            t = np.arange(c.shape[1])[None] - late[:, None]
            c = np.take_along_axis(np.concatenate([np.broadcast_to(start, (n, 1, NJ)), c], 1), np.maximum(t + 1, 0)[..., None], 1)
        return c

    def run(self, init, ctrl, models=None):
        s, sens = self.pool.rollout(models or [self.models[i % len(self.models)] for i in range(len(ctrl))], self.data,
                                    np.broadcast_to(init, (len(ctrl), self.size)).copy(), ctrl)
        return np.nan_to_num(s, nan=0, posinf=0, neginf=0)

    def settle(self, how, p=STAND, wobble=0.0, seconds=1.5, n=None):
        """Drop n penguins in a posture, holding pose p, and let them come to rest. Returns their states."""
        n = n or len(self.models)
        s = np.zeros((n, self.size))
        for i in range(n):
            roll, pitch = np.radians(SETTLE[how]) + self.rng.uniform(-1, 1, 2) * wobble
            yaw = self.rng.uniform(-np.pi, np.pi) if wobble else 0
            q = np.zeros(4)
            mujoco.mju_euler2Quat(q, np.array([yaw, pitch, roll]), "zyx")
            s[i, 4:8] = q
            s[i, 3] = {"stand": .0655 + self.d.leg_extra, "sit": .045}.get(how, .085)
            s[i, 1 + self.qadr] = np.clip(p, self.lo, self.hi)
        c = np.broadcast_to(p, (n, int(seconds / self.dt), NJ)).copy()
        out = self.run(s, c)[:, -1]
        out[:, 0] = 0
        out[:, 1:3] = 0
        return out

    # what happened
    def up(self, S):
        return 1 - 2 * (S[..., 5] ** 2 + S[..., 6] ** 2)

    def nose(self, S):
        """height component of the direction the belly faces: -1 face down, +1 on its back"""
        return 2 * (S[..., 5] * S[..., 7] - S[..., 4] * S[..., 6])

    def speed(self, S):
        return np.abs(S[..., 1 + self.nq:1 + self.nq + 6]).mean(-1)

    def joints(self, S):
        return S[..., 1 + self.qadr]


def is_standing(b, S, seconds=.4):
    t = S[:, -int(seconds / b.dt):]
    return (b.up(t).min(1) > .96) & (np.abs(t[..., 3] - .0635 - b.d.leg_extra).max(1) < .008) & (b.speed(t).mean(1) < .25)


def is_sitting(b, S, seconds=.4):
    t = S[:, -int(seconds / b.dt):]
    return (b.up(t).min(1) > .85) & (t[..., 3].max(1) < .046) & (b.speed(t).mean(1) < .25)


def is_prone(b, S, seconds=.2):
    t = S[:, -int(seconds / b.dt):]
    return (b.nose(t).max(1) < -.8)


def standing(b, S):
    t = S[:, -int(.4 / b.dt):]
    up, z = b.up(t).mean(1), t[..., 3]
    near = np.clip(1 - np.abs(z - .0635 - b.d.leg_extra).mean(1) / .03, 0, 1) * (up > .8)
    return 5 * (up + 1) / 2 + 2.5 * near + .5 * np.exp(-3 * b.speed(t).mean(1)) * (up > .8) + 2 * is_standing(b, S)


def sitting(b, S):
    t = S[:, -int(.4 / b.dt):]
    up, z = b.up(t).mean(1), t[..., 3].mean(1)
    hit = np.abs(np.diff(S[:, ::5, 1 + b.nq + 2], axis=1)).max(1)
    return 4 * np.clip((up + .2) / 1.2, 0, 1) + 3 * np.clip(1 - np.maximum(z - .038, 0) / .045, 0, 1) * (up > .8) + np.exp(-hit / .4) + 2 * is_sitting(b, S)


def prone(b, S):
    t = S[:, -int(.2 / b.dt):]
    return 3 * (1 - b.nose(t).mean(1)) + 1 * (1 - b.nose(S[:, ::10]).min(1)) + 2 * is_prone(b, S)


def cem(b, init, score, k, x0=None, end=None, start=STAND, iters=25, pop=96, sig=.6, tmin=.1, tmax=.7, hold=1.0,
        rate=6.0, seed=0, per=1, delay=0.0, good=9.6):
    """per: how many different penguins judge each try. Returns (score, poses, times)."""
    rng, F = np.random.default_rng(seed), b.free + 1
    mu = np.zeros(k * F) if x0 is None else x0.copy()
    sd, best = np.full(k * F, sig), (-1e9, None)
    init = np.atleast_2d(init)
    for _ in range(iters):
        P = np.clip(mu + sd * rng.standard_normal((pop, k * F)), -1, 1)
        P[0] = np.clip(mu, -1, 1)
        if best[1] is not None:
            P[1] = best[1]
        poses, T = unpack(b, P, k, tmin, tmax, end)
        who = rng.integers(len(b.models), size=per)
        who = np.tile(who, pop)
        c = b.controls(np.repeat(poses, per, 0), np.repeat(T, per, 0), start, hold, rate, rng.uniform(0, delay, per)[None].repeat(pop, 0).ravel() if delay else 0)
        S = b.run(init[who % len(init)], c, [b.models[w] for w in who])
        s = score(b, S).reshape(pop, per)
        s = s.mean(1) if per > 1 else s[:, 0]
        o = np.argsort(-s)[:pop // 8]
        if per > 1 or s[o[0]] > best[0]:
            best = (float(s[o[0]]), P[o[0]].copy())
        mu, sd = .3 * mu + .7 * P[o].mean(0), .3 * sd + .7 * (P[o].std(0) + .02)
        if per == 1 and best[0] > good:
            break
    poses, T = unpack(b, best[1][None], k, tmin, tmax, end)
    return best[0], poses[0], T[0]


def unpack(b, P, k, tmin, tmax, end):
    P = P.reshape(len(P), k, b.free + 1)
    poses, T = b.decode(P[..., :-1]), tmin + (P[..., -1] + 1) / 2 * (tmax - tmin)
    end = STAND if end is None else end
    return np.concatenate([poses, np.broadcast_to(end, (len(P), 1, NJ))], 1), np.concatenate([T, np.full((len(P), 1), .3)], 1)


def pack(b, poses, T, tmin=.1, tmax=.7):
    return np.concatenate([np.append(b.encode(p), 2 * (t - tmin) / (tmax - tmin) - 1) for p, t in zip(poses, T)])
