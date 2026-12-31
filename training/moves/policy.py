"""Trains one policy that gets up from any fall, sits down and rises again.

python policy.py train NAME --minutes 20      then      python policy.py test NAME
Method: PPO, as explained in ../rl/docs/rl-lesson.md. The robot, motors and randomness are in robot.py.
"""
import argparse, json, math, os, time
from pathlib import Path

import mujoco
import numpy as np
import torch
from mujoco import rollout
from torch import nn

from robot import BODY, JOINTS, LOAD_FRICTION, Design, Servo, build, motor, randomized

HERE = Path(__file__).resolve().parent
ACT = [0, 1, 2, 3, 4, 5, 7, 8]                  # legs, then flippers. The head keeps still
SWAP, SIGN = [3, 4, 5, 0, 1, 2, 7, 6], [-1, 1, 1, -1, 1, 1, 1, 1]
OBS_SWAP = list(range(6)) + [6 + i for i in SWAP] + [14 + i for i in SWAP] + [22 + i for i in SWAP] + [30] + [31 + i for i in SWAP]
OBS_SIGN = [-1, 1, -1, 1, -1, 1] + SIGN * 3 + [1] + SIGN
OBS = 39      # gyro 3, gravity 3, joint angles 8, joint speeds 8, last action 8, goal (0 stand, 1 sit), motor targets 8
TICK = 0.02
STAND_Z = 0.0635
FOOT = np.radians([-68, 50])
STEP = np.radians([.088] * 6 + [.293] * 2)    # smallest angle each servo can report, legs then flippers
SMOOTH = 0.3      # each tick the motors go this share of the way to what the policy asks. Stops shaking


# Small servos have label figures only. Labels were too high for the HD-1910, so these keep two thirds at the joint.
FLIP = {"scs": Servo(.23, .23, 10.5, 1.0e-3, .010, 2.0), "sts": Servo(.45, .45, 11.6, 1.6e-3, .015, 3.0)}


def design(a):
    flip = FLIP[a.flip] if a.flip in FLIP else motor(limit=a.flip_limit)
    return Design(hip_pitch=(-a.hip, 30), ankle=(-a.ankle, a.ankle), flipper=(-100, 180), flipper_length=a.flipper / 1000,
                  leg=motor(limit=a.leg_limit), flip=flip, body=getattr(a, "body", None) or BODY)


def build_limits(d):
    return build(d).actuator_forcerange.copy()


class World:
    """n different penguins on the floor, stepped together."""

    def __init__(self, d, n, seed=0, noise=True, episode=6.0, fixed=None, weak=0.0, kinds=(.2, .3, .1, .1, .1, .1, .1)):
        self.n, self.noise, self.d, self.fixed = n, noise, d, fixed
        self.rng = np.random.default_rng(seed)
        self.models = randomized(d, n, seed) if noise else [build(d)] * n
        self.kinds = np.array(kinds) / np.sum(kinds)
        for i in np.flatnonzero(self.rng.random(n) < weak) if weak else []:      # extra practice with weak motors
            self.models[i].actuator_forcerange[:] = build_limits(d) * self.rng.uniform(.70, .95)
        m = self.models[0]
        ids = m.actuator_trnid[:, 0]
        self.qa, self.va, self.nq, self.nv = m.jnt_qposadr[ids], m.jnt_dofadr[ids], m.nq, m.nv
        self.lo, self.hi = m.jnt_range[ids, 0], m.jnt_range[ids, 1]
        self.stand = np.zeros(9); self.stand[[2, 5]] = np.radians(-5)
        self.sitting = np.zeros(9); self.sitting[[1, 4]] = np.maximum(self.lo[1], np.radians(-75)); self.sitting[[7, 8]] = np.radians(-10)
        self.sub = round(TICK / m.opt.timestep)
        self.fric = [x.dof_frictionloss for x in self.models]
        self.base = np.array([f[self.va].copy() for f in self.fric])
        self.loss = np.array([x.dof_damping[self.va] for x in self.models])
        self.kp = np.array([x.actuator_gainprm[:, 0] for x in self.models])
        self.lim = np.array([x.actuator_forcerange[:, 1] for x in self.models])
        self.load = LOAD_FRICTION * (self.rng.uniform(.5, 1.5, (n, 1)) if noise else np.ones((n, 1)))
        th = os.cpu_count()
        self.pool, self.data = rollout.Rollout(nthread=th), [mujoco.MjData(m) for _ in range(th)]
        self.S = np.zeros((n, mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS)))
        self.act, self.target, self.last_target = np.zeros((n, 8)), np.tile(self.stand, (n, 1)), np.tile(self.stand, (n, 1))
        self.goal, self.age = np.zeros(n), np.zeros(n)
        self.length = round(episode / TICK)
        self.delay = self.rng.integers(0, self.sub + 1, n) if noise else np.zeros(n, int)
        on = 1.0 if noise else 0.0
        self.bias = self.rng.uniform(-1, 1, (n, 3)) * .03 * on
        self.zero = self.rng.uniform(-1, 1, (n, 8)) * math.radians(1.5) * on
        self.tilt = self.rng.uniform(-1, 1, (n, 3)) * math.radians(2.5) * on
        self.push, self.strain = np.zeros((n, 9)), np.zeros((n, 9))
        self.hard, self.off = np.zeros((n, 9)), np.zeros((n, 9))
        self.read, self.read_speed = np.zeros((n, 8)), np.zeros((n, 8))
        self.toe = FOOT[0]
        self.make_starts()
        self.reset(np.ones(n, bool))
        self.age = self.rng.integers(0, self.length, n).astype(float)

    def drop(self, k, kind=None):
        """States of k penguins lying, sitting or standing around, with their joints anywhere."""
        S = np.zeros((k, self.S.shape[1]))
        r = self.rng
        kinds = np.array(["any", "back", "front", "left", "right", "stand", "sit"])
        kind = np.array([kind] * k) if kind else r.choice(kinds, k, p=self.kinds)
        P = r.uniform(self.lo, self.hi, (k, 9)) * r.uniform(0, 1, (k, 1)); P[:, 6] = 0
        for i in range(k):
            rp = {"any": r.uniform(-np.pi, np.pi, 2), "back": (0, -1.57), "front": (0, 1.57), "left": (-1.57, 0), "right": (1.57, 0)}.get(kind[i], (0, 0))
            rp = np.array(rp) + r.uniform(-.25, .25, 2) * (kind[i] not in ("stand", "sit"))
            q = np.zeros(4)
            mujoco.mju_euler2Quat(q, np.array([r.uniform(-np.pi, np.pi), rp[1], rp[0]]), "zyx")
            S[i, 4:8], S[i, 3] = q, .1
            if kind[i] == "stand": P[i], S[i, 3] = self.stand + r.uniform(-.05, .05, 9), .066
            if kind[i] == "sit": P[i], S[i, 3] = self.sitting + r.uniform(-.1, .1, 9), .042
        P[:, 6] = 0
        P = self.clear_of_body(self.apart(np.clip(P, self.lo, self.hi)))
        S[:, 1 + self.qa] = P
        ctrl, first = np.repeat(P[:, None], 250, 1), None
        S[:, 1 + self.qa] = P
        first, out = S.copy(), []
        # The motors are off while it falls and lies still, as on the robot.
        gains = [(m.actuator_gainprm.copy(), m.actuator_biasprm.copy()) for m in self.models[:min(k, self.n)]]
        for m in self.models[:min(k, self.n)]: m.actuator_gainprm[:] = 0; m.actuator_biasprm[:] = 0
        for i in range(0, k, self.n):
            c = ctrl[i:i + self.n]
            out.append(np.nan_to_num(self.pool.rollout(self.models[:len(c)], self.data, S[i:i + self.n], c)[0][:, -1]))
        for m, (g, h) in zip(self.models, gains): m.actuator_gainprm[:] = g; m.actuator_biasprm[:] = h
        S = np.concatenate(out)
        up = np.isin(kind, ("stand", "sit"))      # these are in control already
        S[up] = first[up]
        P[~up] = np.clip(S[~up][:, 1 + self.qa], self.lo, self.hi)     # the last motor targets are where the joints are now
        P[:, 6] = 0
        S[:, :3] = 0
        S[:, 1 + self.nq:1 + self.nq + self.nv] *= .5
        return S, P

    def make_starts(self):
        self.starts, self.start_pose = self.drop(max(1024, self.n)) if self.fixed is None else self.drop(self.n, self.fixed)
        if self.fixed is None:
            S, P = self.halfway()
            self.starts, self.start_pose = np.concatenate([self.starts, S]), np.concatenate([self.start_pose, P])
            chance = np.r_[np.full(len(self.starts) - len(S), .5 / (len(self.starts) - len(S))), np.full(len(S), .5 / len(S))]
            self.chance = chance / chance.sum()

    def halfway(self):
        """Snapshots from the worked examples, so that practice also starts in the middle of a move."""
        S, P = [], []
        for f in sorted((HERE / "runs").glob("demo_*.npz")):
            z = np.load(f)
            i = self.rng.choice(len(z["S"]), min(4000, len(z["S"])), replace=False)
            S.append(z["S"][i]); P.append(z["c"][i])
        S, P = np.concatenate(S).astype(float), np.concatenate(P).astype(float)
        S[:, :3] = 0; P[:, 6] = 0
        ok = np.abs(S[:, 1 + self.nq:]).max(1) < 60
        return S[ok], P[ok]

    def clear_of_body(self, P):
        """Toes must miss the belly and heels the back: hip pitch plus ankle stays between -68 and 50 degrees. Only the ankle gives way."""
        for hip, ankle in ((1, 2), (4, 5)):
            total = P[:, hip] + P[:, ankle]
            P[:, ankle] = np.clip(P[:, ankle] + np.clip(total, self.toe, FOOT[1]) - total, self.lo[ankle], self.hi[ankle])
        return P

    @staticmethod
    def apart(P):
        """The feet are 2 mm apart: both legs together may lean inward at most 1 degree. Same rule as the walk."""
        push = np.maximum(P[:, 3] - P[:, 0] - math.radians(1), 0) / 2
        P[:, 0] += push; P[:, 3] -= push
        return P

    def reset(self, mask):
        k = int(mask.sum())
        if not k: return
        pick = self.rng.choice(len(self.starts), k, p=self.chance) if self.fixed is None else np.flatnonzero(mask)
        self.S[mask] = self.starts[pick]
        self.target[mask] = self.last_target[mask] = self.start_pose[pick]
        self.act[mask], self.age[mask], self.push[mask], self.strain[mask] = 0, 0, 0, 0
        self.hard[mask] = self.off[mask] = 0
        self.goal[mask] = self.rng.random(k) < .3 if self.fixed is None else 0
        self.seen = self.look()
        self.read[mask] = self.reading()[mask]
        self.read_speed[mask] = 0

    def reading(self):
        """Joint angles as the servos report them: a little off, and in steps. The robot works out speed from two readings."""
        j = self.S[:, 1 + self.qa][:, ACT] + self.zero
        return np.round((j + self.rng.uniform(-.5, .5, j.shape) * STEP) / STEP) * STEP

    def look(self):
        q = self.S[:, 4:8]
        w, x, y, z = q.T
        down = -np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1)   # gravity in body axes
        v = self.S[:, 1 + self.nq:1 + self.nq + self.nv]
        return down, v[:, 3:6].copy(), self.S[:, 1 + self.qa][:, ACT], v[:, self.va][:, ACT]

    def obs(self):
        down, gyro, j, jv = self.seen
        if self.noise:
            r = self.rng
            down = down + np.cross(self.tilt, down) + r.normal(0, .015, down.shape)
            down = down / np.linalg.norm(down, axis=1, keepdims=True)
            gyro = gyro + self.bias + r.normal(0, .04, gyro.shape)
            j, jv = self.read, self.read_speed
        return np.concatenate([gyro / 4, down, (j - self.stand[ACT]) / .8, jv / 5, self.act, self.goal[:, None], (self.target[:, ACT] - self.stand[ACT]) / .8], 1).clip(-5, 5).astype(np.float32)

    def critic(self):
        down, gyro, j, jv = self.seen
        v = self.S[:, 1 + self.nq:4 + self.nq]
        return np.concatenate([gyro / 4, down, (j - self.stand[ACT]) / .8, jv / 5, self.act, self.goal[:, None], (self.S[:, 3:4] - .05) / .03, v / .3, self.push / .3, (self.target[:, ACT] - self.stand[ACT]) / .8], 1).clip(-5, 5).astype(np.float32)

    def step(self, action):
        a = np.clip(action, -1, 1)
        old, self.act = self.act, a
        st = self.stand[ACT]
        want = np.zeros((self.n, 9))
        want[:, ACT] = np.where(a > 0, st + a * (self.hi[ACT] - st), st + a * (st - self.lo[ACT]))
        return self.drive(self.smoothed(want), old)

    def smoothed(self, want):
        want = self.clear_of_body(self.apart(want))
        return self.target + np.clip(SMOOTH * (want - self.target), -.2, .2)

    def drive(self, target, old=None):
        """One tick of physics towards these motor targets (n, 9)."""
        old = self.act if old is None else old
        # The robot lets go of a flipper that asked for over 80% drive for 1 s in a row, moving or not, for 10 s.
        limp = self.off > 0
        target = np.where(limp, self.S[:, 1 + self.qa], target)
        self.off = np.maximum(self.off - TICK, 0)
        self.last_target, self.target = self.target, target
        late = np.arange(self.sub)[None, :, None] < self.delay[:, None, None]
        ctrl = np.where(late, self.last_target[:, None], self.target[:, None])
        # Gears lose a share of whatever is pushed through them, more when pushing harder.
        for f, b in zip(self.fric, self.base + self.load * np.abs(self.push)):
            f[self.va] = b
        before = self.S[:, 1 + self.nq:4 + self.nq].copy()
        out, _ = self.pool.rollout(self.models, self.data, self.S, ctrl)
        bad = ~np.isfinite(out).all((1, 2)) | (np.abs(out[:, -1, 1 + self.nq:]).max(1) > 200)
        self.S = np.nan_to_num(out[:, -1]).copy()
        q, v = self.S[:, 1 + self.qa], self.S[:, 1 + self.nq:][:, self.va]
        # Before friction: this is what the motor current follows.
        self.push = np.clip(self.kp * (self.target - q), -self.lim, self.lim) - self.loss * v
        # Seconds each motor has pushed above 80% of its limit without moving. The robot switches off after 1.5.
        stuck = (np.abs(self.push) > .8 * self.lim) & (np.abs(v) < .3)
        self.strain = np.where(stuck, self.strain + TICK, 0)
        asks = np.abs(self.kp * (self.target - q)) > .8 * self.lim
        asks[:, :7] = False
        self.hard = np.where(asks, self.hard + TICK, 0)
        blocked = self.hard > .99
        self.off[blocked], self.hard[blocked] = 10, 0
        read = self.reading()
        self.read, self.read_speed = read, (read - self.read) / TICK
        self.seen = self.look()
        r = self.reward(old, before)
        r[bad] = -5
        self.age += 1
        done = self.age >= self.length
        if self.fixed is None:
            flip = self.rng.random(self.n) < TICK / 4.0
            self.goal[flip] = self.rng.random(int(flip.sum())) < .35
        return r.astype(np.float32), bad, done

    def reward(self, old, before):
        down, gyro, j, jv = self.seen
        up, nose, z = -down[:, 2], -down[:, 0], self.S[:, 3]
        sit, stand = self.goal, 1 - self.goal
        upright = np.clip(up, 0, 1)
        off_stand = np.square(j - self.stand[ACT])[:, :6].sum(1) + .2 * np.square(j[:, 6:]).sum(1)
        off_sit = np.square(j - self.sitting[ACT])[:, :6].sum(1) + .2 * np.square(j[:, 6:] - self.sitting[7]).sum(1)
        tall = np.clip((z - .045) / (STAND_Z - .045), 0, 1)
        low = np.clip(1 - np.abs(z - .040) / .025, 0, 1)
        # Asked to stand, sitting and lying on its back pay less than lying on its belly, which is where standing up starts.
        r = sit * (up + 1) / 2
        r += stand * (1.0 * (1 - nose) / 2 + 2.5 * upright**2 * tall + 5.0 * (up > .9) * (z > .055) * np.exp(-off_stand / .15))
        r += sit * (2.0 * upright**2 * low + 4.0 * (up > .85) * (z < .048) * np.exp(-off_sit / .3))
        calm = .15 + .85 * (up > .9)
        r -= .15 * calm * np.square(self.act - old).sum(1)
        r -= .004 * calm * np.square(jv).sum(1)
        r -= (.02 + .10 * sit * (up > .85)) * np.square(self.push[:, ACT] / .294).sum(1)   # seated, the motors should rest
        r -= .02 * calm * np.square(gyro).sum(1).clip(max=60)
        hit = np.abs(self.S[:, 1 + self.nq:4 + self.nq] - before).max(1)
        r -= 3.0 * np.clip(self.strain - .2, 0, .8).sum(1)
        r -= 2.0 * np.clip(self.hard - .4, 0, .6).sum(1) + .5 * (self.off > 0).sum(1)
        self.hit = hit      # change of speed within one tick, m/s
        r -= .8 * np.clip(hit - .25, 0, 2)
        return r * TICK

    def standing(self):
        down, gyro, j, jv = self.seen
        return (-down[:, 2] > .95) & (np.abs(self.S[:, 3] - STAND_Z) < .009) & (np.abs(gyro).max(1) < 1.0) & (np.abs(self.target[:, :6] - self.stand[:6]).max(1) < math.radians(18))

    def seated(self):
        down, gyro, j, jv = self.seen
        return (-down[:, 2] > .85) & (self.S[:, 3] < .048) & (np.abs(gyro).max(1) < 1.0)


def net(sizes):
    L = []
    for a, b in zip(sizes[:-1], sizes[1:]): L += [nn.Linear(a, b), nn.ELU()]
    return nn.Sequential(*L[:-1])


class Actor(nn.Module):
    def __init__(self, hidden=(128, 64)):
        super().__init__()
        self.net = net([OBS, *hidden, 8])
        with torch.no_grad(): self.net[-1].weight *= .01
        self.log_std = nn.Parameter(torch.full((8,), math.log(.35)))

    def forward(self, x): return self.net(x)


def train(a):
    FOOT[0] = math.radians(-a.toe)
    torch.manual_seed(a.seed); torch.set_num_threads(4)
    d, out = design(a), HERE / "runs" / a.name
    out.mkdir(parents=True, exist_ok=True)
    w = World(d, a.robots, a.seed, weak=a.weak, kinds=(.2, a.back, .1, .1, .1, .1, .1))
    pi, vf = Actor(), net([w.critic().shape[1], 192, 128, 1])
    if a.start_from:
        s = torch.load(a.start_from, weights_only=True); pi.load_state_dict(s["pi"]); vf.load_state_dict(s["vf"])
        with torch.no_grad(): pi.log_std.clamp_(min=math.log(.18))
    if a.imitate:
        EO, EA = examples(w)
        if not a.start_from: imitate(pi, EO, EA)
        torch.save({"pi": pi.state_dict(), "vf": vf.state_dict(), "args": {k: v for k, v in vars(a).items() if k != "func"}}, out / "copied.pt")
    params = [*pi.parameters(), *vf.parameters()]
    opt, lr = torch.optim.Adam(params, 1e-3), 1e-3
    sw, sg = torch.tensor(OBS_SWAP), torch.tensor(OBS_SIGN, dtype=torch.float32)
    aw, ag = torch.tensor(SWAP), torch.tensor(SIGN, dtype=torch.float32)
    T, gam, lam, t0, it, ticks = 24, .993, .95, time.time(), 0, 0
    while (gone := (time.time() - t0) / 60) < a.minutes:
        frac = gone / a.minutes
        # Begin with the toe room it already knows, then tighten to the real one during the first 40%.
        w.toe = math.radians(-max(a.toe, a.toe_from + (a.toe - a.toe_from) * frac / .4))
        O, C, A, L, R, V, D, M = [], [], [], [], [], [], [], []
        with torch.no_grad():
            std = pi.log_std.exp()
            for _ in range(T):
                o, c = torch.from_numpy(w.obs()), torch.from_numpy(w.critic())
                mu = pi(o); act = mu + std * torch.randn_like(mu); v = vf(c)[:, 0]
                r, bad, done = w.step(act.numpy())
                r = torch.from_numpy(r)
                if done.any():   # out of time, not a failure: count what it would still have earned
                    r = r + gam * vf(torch.from_numpy(w.critic()))[:, 0] * torch.from_numpy(done & ~bad)
                over = done | bad
                w.reset(over)
                for l, x in zip((O, C, A, L, R, V, D, M), (o, c, act, (-.5 * ((act - mu) / std)**2 - std.log()).sum(1), r, v, torch.from_numpy(over).float(), mu)): l.append(x)
            nxt, run, adv = vf(torch.from_numpy(w.critic()))[:, 0], 0, [None] * T
            for t in reversed(range(T)):
                live = 1 - D[t]; run = R[t] + gam * nxt * live - V[t] + gam * lam * live * run
                adv[t], nxt = run, V[t]
        adv = torch.stack(adv); ret = (adv + torch.stack(V)).flatten()
        O, C, A, L, V, M = (torch.cat(x) for x in (O, C, A, L, V, M)); adv = adv.flatten(); adv = (adv - adv.mean()) / (adv.std() + 1e-8)
        for _ in range(4):
            for i in torch.randperm(len(O)).chunk(4):
                s = pi.log_std.exp(); lp = lambda m, x: (-.5 * ((x - m) / s)**2 - s.log()).sum(1)
                m1, m2 = pi(O[i]), pi(O[i][:, sw] * sg)
                ratio = (torch.cat([lp(m1, A[i]), lp(m2, A[i][:, aw] * ag)]) - L[i].repeat(2)).exp(); g = adv[i].repeat(2)
                ploss = -torch.min(ratio * g, ratio.clamp(.8, 1.2) * g).mean()
                vloss = ((vf(C[i])[:, 0] - ret[i])**2).mean()
                early = a.imitate and gone < 1.0   # let the critic catch up before changing the policy
                loss = vloss if early else ploss + vloss - (0 if a.imitate else .001) * (1 - frac) * s.log().sum()
                if a.imitate and not early and frac < .6:      # a reminder of the examples, fading out
                    j = torch.randint(len(EO), (1024,)); loss = loss + a.remind * (1 - frac / .6) * (pi(EO[j]) - EA[j]).square().mean()
                with torch.no_grad(): kl = (((std**2 + (m1 - M[i])**2) / (2 * s**2)) + (s / std).log() - .5).sum(1).mean().item()
                lr = max(lr / 1.5, 1e-5) if kl > .02 else min(lr * 1.5, 2e-3) if kl < .005 else lr
                for p in opt.param_groups: p["lr"] = lr
                opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(params, 1.0); opt.step()
                with torch.no_grad(): pi.log_std.clamp_(math.log(.08), math.log(.25 if a.imitate and frac < .5 else 1.0 if frac < .5 else (.25 if a.imitate else 1.0) * (1 - 1.3 * (frac - .5))))
        it += 1; ticks += T * w.n
        if it % 20 == 0:
            old = w.age > 200
            st, si = w.standing(), w.seated()
            row = dict(min=round(gone, 1), Mticks=round(ticks / 1e6, 1), points=round(float(torch.stack(R).mean()) / TICK, 2),
                       stands=round(float(st[old & (w.goal == 0)].mean()), 2), sits=round(float(si[old & (w.goal == 1)].mean()), 2), noise=round(float(pi.log_std.detach().exp().mean()), 2))
            print(json.dumps(row), flush=True)
            torch.save({"pi": pi.state_dict(), "vf": vf.state_dict(), "args": {k: v for k, v in vars(a).items() if k != "func"}}, out / "latest.pt")
    torch.save({"pi": pi.state_dict(), "vf": vf.state_dict(), "args": {k: v for k, v in vars(a).items() if k != "func"}}, out / "latest.pt")


def examples(w):
    """The worked examples as pairs: sensor values in, motor commands out."""
    st, O, A = w.stand[ACT], [], []
    for f in sorted((HERE / "runs").glob("demo_*.npz")):
        z = np.load(f); S, c, at = z["S"].astype(float), z["c"].astype(float)[:, ACT], 0
        goal = float(f.stem.split("_")[1] == "sit")
        for n in z["n"]:
            s, u = S[at:at + n], c[at:at + n]; at += n
            prev = np.concatenate([u[:1], u[:-1]])
            want = np.clip(prev + (u - prev) / SMOOTH, w.lo[ACT], w.hi[ACT])
            act = np.where(want > st, (want - st) / (w.hi[ACT] - st), (want - st) / (st - w.lo[ACT]))
            q0, x, y, zz = s[:, 4:8].T
            down = -np.stack([2 * (x * zz - q0 * y), 2 * (y * zz + q0 * x), 1 - 2 * (x * x + y * y)], 1)
            v = s[:, 1 + w.nq:]
            O.append(np.concatenate([v[:, 3:6] / 4, down, (s[:, 1 + w.qa][:, ACT] - st) / .8, v[:, w.va][:, ACT] / 5,
                                     np.concatenate([act[:1] * 0, act[:-1]]), np.full((n, 1), goal), (prev - st) / .8], 1)); A.append(act)
    O, A = torch.tensor(np.concatenate(O).clip(-5, 5), dtype=torch.float32), torch.tensor(np.concatenate(A), dtype=torch.float32)
    return O, A


def imitate(pi, O, A, steps=4000):
    """Teaches the policy to copy the worked examples."""
    sw, sg, aw, ag = torch.tensor(OBS_SWAP), torch.tensor(OBS_SIGN, dtype=torch.float32), torch.tensor(SWAP), torch.tensor(SIGN, dtype=torch.float32)
    size = torch.tensor([.03] * 3 + [.04] * 3 + [.03] * 8 + [.05] * 8 + [.1] * 8 + [0] + [.02] * 8)
    opt = torch.optim.Adam(pi.net.parameters(), 2e-3)
    for k in range(steps):
        i = torch.randint(len(O), (2048,)); o, x = O[i], A[i]
        if k % 2: o, x = o[:, sw] * sg, x[:, aw] * ag
        loss = (pi(o + size * torch.randn_like(o)) - x).square().mean()
        for p in opt.param_groups: p["lr"] = 2e-3 * (1 - k / steps) + 1e-5
        opt.zero_grad(); loss.backward(); opt.step()
    print(f"copied {len(O)} moments, typical error {loss.item()**.5:.2f}", flush=True)
    with torch.no_grad(): pi.log_std.fill_(math.log(.18))


def load(name):
    p = Path(name) if str(name).endswith(".pt") else HERE / "runs" / name / "latest.pt"
    s = torch.load(p, weights_only=True); pi = Actor(); pi.load_state_dict(s["pi"])
    return pi, argparse.Namespace(**s["args"])


@torch.no_grad()
def test(a):
    torch.set_num_threads(4)
    pi, args = load(a.name)
    FOOT[0] = math.radians(-getattr(args, 'toe', 68))
    for k in ('flip', 'leg_limit'):
        if getattr(a, k): setattr(args, k, getattr(a, k))
    d, n = design(args), a.trials
    drive = lambda w: w.step(pi(torch.from_numpy(w.obs())).numpy())
    # Amps per N.m of push, from stall current over stall push. The HD-1910 takes 1.6 A at 0.85, the small servos 1.0 to 1.2.
    leg_a = 1.6 / .85
    per_push = np.r_[np.full(6, leg_a), 0, np.full(2, {"scs": 1.0 / .23, "sts": 1.2 / .45}.get(args.flip, leg_a))]
    print(f"{n} penguins never seen in training, {a.seconds:.0f} s for each move, {1000 * build(d).body_subtreemass[1]:.0f} g")
    for kind, goal in (("front", 0), ("back", 0), ("left", 0), ("right", 0), ("any", 0), ("stand", 1), ("sit", 0)):
        w = World(d, n, 4242, fixed=kind); w.age[:] = 0; w.goal[:] = goal
        worst = np.zeros(n)
        ok, peak, heat, amps, hits = [], np.zeros((n, 9)), np.zeros((n, 9)), [], []
        first = np.full(n, np.nan)
        for t in range(round(a.seconds / TICK)):
            drive(w); good = w.seated() if goal else w.standing()
            first = np.where(np.isnan(first) & good, t * TICK, first)
            ok.append(good); peak = np.maximum(peak, np.abs(w.push)); heat += w.push**2 * TICK / a.seconds
            amps.append(np.abs(w.push) * per_push); hits.append(w.hit); worst = np.maximum(worst, w.strain.max(1))
        ok = np.array(ok)[-25:].mean(0) > .9
        amps = np.array(amps); side = np.stack([amps[..., [0, 1, 2, 7]].sum(-1), amps[..., [3, 4, 5, 8]].sum(-1)]).max(0)
        rms = np.sqrt(heat)
        print(f"{kind:6s} -> {'sit' if goal else 'stand'}: {ok.mean():4.0%}   typically {np.nanmedian(first):.1f} s, slowest tenth {np.nanpercentile(first, 90):.1f} s"
              f" | motor push peak: legs {peak[:, :6].max():.2f}, flippers {peak[:, 7:].max():.2f} N.m | average legs {np.median(rms[:, :6].max(1)):.2f}, flippers {np.median(rms[:, 7:].max(1)):.2f}"
              f" | side current: peak {np.percentile(side.max(0), 95):.1f} A, over 2.5 A for {np.percentile((side > 2.5).sum(0), 95) * TICK:.2f} s | knock {np.percentile(np.max(hits, 0), 95):.1f} m/s | pushing hard without moving, longest: usual {np.median(worst):.1f} s, 95% under {np.percentile(worst, 95):.1f} s, over 1 s {np.mean(worst > 1):.0%}")


def export(a):
    """Writes the robot's file format, with the firmware's own tool, and checks the file against the network."""
    import sys
    sys.path.insert(0, str(HERE.parents[1] / "firmware" / "tools"))
    import policy_file as pf
    pi, args = load(a.name)
    lin = [m for m in pi.net if isinstance(m, nn.Linear)]
    pose = np.zeros(8); pose[[2, 5]] = np.radians(-5)
    std = np.array([4.] * 3 + [1.] * 3 + [.8] * 8 + [5.] * 8 + [1.] * 9 + [.8] * 8)
    data = pf.pack([(m.weight.detach().numpy(), m.bias.detach().numpy()) for m in lin], "elu", 0, np.ones(8), pose, np.zeros(39), std)
    Path(a.out).write_bytes(data)
    p, x = pf.unpack(Path(a.out).read_bytes()), np.random.default_rng(1).normal(0, 1, (300, 39)).astype(np.float32) * std.astype(np.float32)
    with torch.no_grad(): want = pi(torch.tensor(x / std.astype(np.float32)).clamp(-5, 5)).clamp(-1, 1).numpy()
    print(f"{a.out}: {len(data) / 1024:.0f} kB, largest difference from the network {max(np.abs(pf.run(p, i) - j).max() for i, j in zip(x, want)):.1e}")


@torch.no_grad()
def limp(a):
    """Sits, switches the motors off, and checks that it stays seated and can rise afterwards."""
    pi, args = load(a.name); FOOT[0] = math.radians(-getattr(args, "toe", 68))
    n = 100; w = World(design(args), n, 99, fixed="stand"); w.goal[:] = 1
    drive = lambda: w.step(pi(torch.from_numpy(w.obs())).numpy())
    for _ in range(200): drive()
    sat, keep = w.seated(), [(m.actuator_gainprm.copy(), m.actuator_biasprm.copy()) for m in w.models]
    for m in w.models: m.actuator_gainprm[:] = 0; m.actuator_biasprm[:] = 0
    for _ in range(150): w.push[:] = 0; w.drive(w.target.copy())
    down = w.seen[0]; still = (-down[:, 2] > math.cos(math.radians(32)))
    for m, (g, h) in zip(w.models, keep): m.actuator_gainprm[:] = g; m.actuator_biasprm[:] = h
    w.target[:] = np.clip(w.S[:, 1 + w.qa], w.lo, w.hi); w.target[:, 6] = 0; w.act[:], w.push[:], w.goal[:] = 0, 0, 0
    for _ in range(400): drive()
    print(f"seated {sat.mean():.0%}, still upright after 3 s with motors off {still.mean():.0%}, then rose {w.standing().mean():.0%}")


@torch.no_grad()
def tries(a):
    """As on the robot: up to three tries of 8 s, motors off in between."""
    pi, args = load(a.name); FOOT[0] = math.radians(-getattr(args, "toe", 68))
    for kind in ("back", "left", "any"):
        n = 200; w = World(design(args), n, 777, fixed=kind); up, log = np.zeros(n, bool), []
        for k in range(3):
            for _ in range(400): w.step(pi(torch.from_numpy(w.obs())).numpy())
            up = w.standing(); log.append(up.mean())
            idle = np.flatnonzero(~up); keep = [(w.models[i].actuator_gainprm.copy(), w.models[i].actuator_biasprm.copy()) for i in idle]
            for i in idle: w.models[i].actuator_gainprm[:] = 0; w.models[i].actuator_biasprm[:] = 0
            for _ in range(75):      # those already up keep balancing
                w.push[idle] = 0; act = pi(torch.from_numpy(w.obs())).numpy(); w.step(act)
            for i, (g, h) in zip(idle, keep): w.models[i].actuator_gainprm[:] = g; w.models[i].actuator_biasprm[:] = h
            w.target[idle] = np.clip(w.S[idle][:, 1 + w.qa], w.lo, w.hi); w.target[:, 6] = 0; w.act[idle] = 0
        print(kind, "standing after 1, 2 and 3 tries:", " ".join(f"{x:.0%}" for x in log), flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(); sub = p.add_subparsers(required=True)
    t = sub.add_parser("train"); t.set_defaults(func=train)
    for k, v in dict(minutes=20., robots=1024, seed=1, hip=75, ankle=45, flipper=70, leg_limit=.4, flip_limit=.5).items(): t.add_argument("--" + k.replace("_", "-"), type=type(v), default=v)
    t.add_argument("--flip", default="scs"); t.add_argument("--start-from"); t.add_argument("--toe", type=float, default=68); t.add_argument("--toe-from", type=float, default=68); t.add_argument("--body", help="another export of the 3D design"); t.add_argument("--weak", type=float, default=0.0, help="share of penguins with weak motors"); t.add_argument("--back", type=float, default=.3, help="weight of starts on the back, others are 0.1 or 0.2"); t.add_argument("--imitate", action="store_true"); t.add_argument("--remind", type=float, default=1.0); t.add_argument("name")
    t = sub.add_parser("test"); t.set_defaults(func=test); t.add_argument("name"); t.add_argument("--flip"); t.add_argument("--leg-limit", type=float); t.add_argument("--seconds", type=float, default=5.0); t.add_argument("--trials", type=int, default=200)
    t = sub.add_parser("export"); t.set_defaults(func=export); t.add_argument("name"); t.add_argument("out")
    t = sub.add_parser("tries"); t.set_defaults(func=tries); t.add_argument("name")
    t = sub.add_parser("limp"); t.set_defaults(func=limp); t.add_argument("name")
    a = p.parse_args(); a.func(a)
