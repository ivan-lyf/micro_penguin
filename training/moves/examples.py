"""Collects worked examples of each move for policy.py to learn from.

python examples.py MOVE FIRST SECONDS     searches a solution for each different penguin, starting from the ones in seeds/.
"""
import sys, time
import numpy as np
from robot import Design, Servo, hd1910, randomized
from search import *
from train import MOVES, ends, sit_pose

if __name__ == "__main__":
    move, first, budget = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
    how, goal, passed, k, sym, tmax, rate = MOVES[move]
    d = Design(leg=hd1910(limit=.4), flip=Servo(.15, .15, 10.5, 1e-3, .01, 2.))
    z = np.load({"up": "seeds/front.npz", "roll": "seeds/back.npz", "sitroll": "seeds/sitroll.npz", "sit": "seeds/sit.npz"}[move])
    b, t0, out, tried, solved = Bench(d, symmetric=sym, seed=first), time.time(), [], 0, 0
    k = min(len(z["poses"]) - 1, 8)
    st, en = ends(d, move)
    ms = randomized(d, 400, 1000 + first, b.dt, b.base)
    x = pack(b, z["poses"][:k], z["T"][:k], .1, tmax)
    pool = [x]
    while time.time() - t0 < budget and tried < 400:
        m = ms[tried]; tried += 1; b.models = [m]
        s0 = b.settle(how, sit_pose(d) if how == "sit" else STAND, wobble=.25 if how in ("front", "back") else .03, n=1)
        r = cem(b, s0, goal, k, x0=pool[b.rng.integers(len(pool))], end=en, start=st, seed=tried, sig=.3, iters=10, pop=48, hold=.6, tmax=tmax, rate=rate, good=9.3)
        if r[0] < 8.8: continue
        solved += 1; pool = (pool + [pack(b, r[1][:k], r[2][:k], .1, tmax)])[-20:]
        # The same solution from slightly different starts. Keep the ones that work.
        n = 12
        init = np.concatenate([s0, b.settle(how, sit_pose(d) if how == "sit" else STAND, wobble=.2 if how in ("front", "back") else .03, n=n - 1)])
        c = b.controls(np.repeat(r[1][None], n, 0), np.repeat(r[2][None], n, 0), st, .8, rate, b.rng.uniform(0, .02, n))
        S = b.run(init, c)
        for i in np.flatnonzero(passed(b, S)):
            step = round(.02 / b.dt)
            out.append((np.concatenate([init[i][None], S[i]])[:-1:step].astype(np.float32), c[i, step - 1::step].astype(np.float32)))
    np.savez_compressed(f"runs/demo_{move}_{first}.npz", S=np.concatenate([o[0] for o in out]), c=np.concatenate([o[1] for o in out]), n=[len(o[0]) for o in out])
    print(f"{move} {first}: solved {solved} of {tried} penguins, {len(out)} examples", flush=True)
