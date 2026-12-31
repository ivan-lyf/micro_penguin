"""How close is a backflip? Searches for the best jump on a given motor.

python flip.py air|ground seconds volts limit speed torque inertia
speed, torque and inertia multiply the HD-1910's values, to find what a flip would need.
"""
import sys, time
from dataclasses import replace
import numpy as np
from robot import HERE, Design, hd1910
from search import *


def hull(b):
    m, P = b.base, []
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    d.qpos[:] = 0; d.qpos[3] = 1
    mujoco.mj_kinematics(m, d)
    for g in range(m.ngeom):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.body(m.geom_bodyid[g]).name in ("torso", "head"):
            a = m.geom_dataid[g]
            P.append(m.mesh_vert[m.mesh_vertadr[a]:m.mesh_vertadr[a] + m.mesh_vertnum[a]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    return np.concatenate(P)


def clearance(b, S):
    """Lowest point of body or head above the floor."""
    if not hasattr(b, "hull"):
        b.hull = hull(b)
    w, x, y, z = np.moveaxis(S[..., 4:8], -1, 0)
    down = np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)
    return S[..., 3] + (down @ b.hull.T).min(-1)


def turned(b, S):
    """Degrees turned backwards so far."""
    return -np.degrees(np.cumsum(S[..., 1 + b.nq + 4], 1) * b.dt)


def air(b, S):
    """8 = a full turn before body or head touches the floor. 11 = and lands on its feet."""
    s = S[:, ::2]
    touch, r = clearance(b, s) < .001, turned(b, S)[:, ::2]
    first = np.where(touch.any(1), touch.argmax(1), s.shape[1] - 1)
    before = np.maximum.accumulate(r, 1)[np.arange(len(s)), first]
    good = ~touch.any(1) & (r[:, -1] > 300) & (b.up(s[:, -40:]).mean(1) > .9)
    sane = np.abs(S[..., 1 + b.nq:]).max((1, 2)) < 300
    return np.where(sane, 8 * np.clip(before, 0, 360) / 360 + 5 * np.clip(s[..., 3].max(1) - .06, 0, .4) + 3 * good, -1)


def ground(b, S):
    """10 = a full backward turn on the floor, ending face down (ready to stand up) after going over its head."""
    r = turned(b, S)
    side = np.abs(S[..., 1 + b.nq + 3]).mean(1)
    return 7 * np.clip(r[:, -1], 0, 270) / 270 + 1 * np.exp(-side) + 2 * (is_prone(b, S) & (r[:, -1] > 220))


def stronger(volts, limit, sp, tq, ine):
    s = hd1910(volts, limit, 10)
    return replace(s, stall=s.stall * tq, limit=s.limit * tq, speed=s.speed * sp, inertia=s.inertia * ine, stiffness=s.stiffness * tq)


if __name__ == "__main__":
    how, budget, volts, limit, sp, tq, ine = sys.argv[1], *map(float, sys.argv[2:8])
    s = stronger(volts, limit, sp, tq, ine) if how == "air" else hd1910(volts, limit)
    d = Design(leg=s)
    b, t0, r, i = Bench(d, dt=.002 if how == "air" else .004), time.time(), [], 0
    s0 = b.settle("stand", seconds=.2) if how == "air" else b.settle("back")
    while time.time() - t0 < budget and not (r and max(x[0] for x in r) > (10.8 if how == 'air' else 9.6)):
        r.append(cem(b, s0, air if how == "air" else ground, 5, seed=i, iters=30, pop=72, good=10.8, sig=.7, tmin=.02 if how == "air" else .1, tmax=.25 if how == "air" else .5,
                     hold=.5, rate=60 if how == "air" else 9)); i += 1
    best = max(r, key=lambda x: x[0])
    S = b.run(s0, b.controls(best[1][None], best[2][None], STAND, .5, 60 if how == "air" else 9))
    c = clearance(b, S)[0]; f = np.argmax(c < .001) if (c < .001).any() else len(c) - 1
    (HERE / "runs").mkdir(exist_ok=True)
    np.savez(HERE / "runs" / ("flip_" + "_".join(sys.argv[1:]) + ".npz"), poses=best[1], T=best[2])
    print(f"{how} {volts}V limit {limit} speed x{sp} torque x{tq} inertia x{ine}: score {best[0]:.2f} "
          f"turned {turned(b, S)[0, :f + 1].max() if how=='air' else turned(b,S)[0,-1]:.0f} deg, hips rise {1000 * (S[0, :f + 1, 3].max() - S[0, 0, 3]):.0f} mm ({i} searches, {time.time() - t0:.0f}s)", flush=True)
