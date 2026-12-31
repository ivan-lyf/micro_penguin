"""Can each different penguin stand up at all? Searches separately for each. python feasible.py flip(scs|sts|hd) leg_limit first count seconds"""
import sys, time, zlib
import numpy as np
from robot import Design, Servo, hd1910
from search import *
from train import MOVES, DELAY
fl, lim, first, count, budget = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), float(sys.argv[5])
# joint figures after gear losses; small servos at two thirds of their labels
F = {"scs": Servo(.15, .15, 10.5, 1e-3, .01, 2.), "sts": Servo(.295, .295, 11.6, 1.6e-3, .015, 3.), "hd": hd1910(limit=.5)}
L = float(sys.argv[6]) if len(sys.argv) > 6 else 70
X, C = (float(v) for v in (sys.argv[7:9] or (0, 0)))    # longer leg, shorter toe, mm
d = Design(leg=hd1910(limit=lim), flip=F[fl], flipper_length=L / 1000, leg_extra=X / 1000, toe_cut=C / 1000)
z = np.load("seeds/front.npz")
b = Bench(d); from robot import randomized
ms = randomized(d, first + count, 31, b.dt, b.base)[first:]
for i, m in enumerate(ms):
    b.models = [m]; t = time.time(); s0 = b.settle("front"); wide = .45; best, j = (-1,), 0
    while time.time() - t < budget and best[0] < 9.4:
        r = cem(b, s0, standing, 5, x0=pack(b, z["poses"][:5], z["T"][:5], .1, .8) if j % 3 < 2 else None, seed=j, sig=(.4, .6, .8)[j % 3], iters=14, pop=48, hold=.6, tmax=.8); best = max(best, r, key=lambda x: x[0]); j += 1
    print(f"{fl} leg {lim} L{L:.0f} #{first+i}: {best[0]:.2f}  grip {m.geom_friction[1,0]:.2f} leg push {m.actuator_forcerange[0,1]:.2f} flip push {m.actuator_forcerange[7,1]:.2f} stiffness {m.actuator_gainprm[0,0]:.1f} {time.time()-t:.0f}s", flush=True)
