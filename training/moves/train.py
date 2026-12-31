"""Trains one move on many different penguins, then counts how often it works on penguins it never saw.

python train.py up|roll|sit|sitroll hip ankle flipper_mm seconds [flipper servo: scs|sts] [out folder]
"""
import json, sys, time
from pathlib import Path
import numpy as np
from robot import SCS0009, Design, Servo
from search import *

STS3032 = Servo(0.44, 0.44, 11.6, 1.6e-3, 0.015, 3.0)   # label torque, the rest guessed
MOVES = {  # start, goal, passed, poses, symmetric, longest pose, joint rate
    "up": ("front", standing, is_standing, 5, True, .8, 6),
    "roll": ("back", prone, is_prone, 5, False, .5, 9),
    "sit": ("stand", sitting, is_sitting, 3, True, .7, 4),
    "sitroll": ("sit", prone, is_prone, 5, False, .5, 9),
}
DELAY = .02


def design(h, a, L, servo="scs", back=100):
    return Design(hip_pitch=(-h, 30), ankle=(-a, a), flipper=(-back, 180), flipper_length=L / 1000, flip=STS3032 if servo == "sts" else SCS0009)


def sit_pose(d):
    return pose(max(d.hip_pitch[0], -75), 0, 0)


def starts(b, move, n, wobble=.25):
    how = MOVES[move][0]
    return b.settle(how, sit_pose(b.d) if how == "sit" else STAND, wobble=wobble if how in ("front", "back") else .03, n=n)


def ends(d, move):
    s, g = STAND, None
    if move == "sit": g = sit_pose(d)
    if move == "sitroll": s = sit_pose(d)
    return s, g


def judge(b, move, poses, T, n=None):
    n = n or len(b.models)
    st, _ = ends(b.d, move)
    rng = np.random.default_rng(5)
    c = b.controls(np.repeat(poses[None], n, 0), np.repeat(T[None], n, 0), st, 1.0, MOVES[move][6], rng.uniform(0, DELAY, n))
    S = b.run(starts(b, move, n), c, [b.models[i % len(b.models)] for i in range(n)])
    return MOVES[move][2](b, S), S, c


def learn(d, move, budget, seed=0, verbose=False):
    _, goal, _, k, sym, tmax, rate = MOVES[move]
    st, en = ends(d, move)
    t0, one = time.time(), Bench(d, symmetric=sym)
    h, a = -d.hip_pitch[0], d.ankle[1]
    guess = [pose(-h, -a, 90), pose(-h, 0, 60), pose(-h * .9, 20, 60), pose(-h * .6, min(a, 30), 0), pose(-h * .3, 15, 0)]
    first, i, best = one.settle(MOVES[move][0], st), 0, (-1,)
    while time.time() - t0 < budget * .45 and best[0] < 9.4:       # 1. any solution on the average penguin
        x0 = pack(one, guess, [.5, .4, .4, .4, .4], .1, tmax) if move == "up" and i % 2 == 0 else None
        r = cem(one, first, goal, k, x0=x0, end=en, start=st, seed=seed + i, sig=.4 if x0 is not None else .65, iters=14 if sym else 22, pop=72, hold=.6, tmax=tmax, rate=rate)
        best, i = max(best, r, key=lambda x: x[0]), i + 1
    if verbose: print(f"  average penguin: {best[0]:.2f} after {time.time() - t0:.0f}s", flush=True)
    many = Bench(d, robots=48, seed=seed + 1, symmetric=sym)       # 2. then make it work on many
    many.rng = np.random.default_rng(seed)
    init = starts(many, move, 48)
    x, sig = pack(many, best[1][:k], best[2][:k], .1, tmax), .25
    while time.time() - t0 < budget:
        r = cem(many, init, goal, k, x0=x, end=en, start=st, seed=int(time.time() * 10) % 10**6, sig=sig, iters=5, pop=40, per=8, delay=DELAY, hold=.7, tmax=tmax, rate=rate)
        x, sig = pack(many, r[1][:k], r[2][:k], .1, tmax), max(.08, sig * .8)
        if verbose: print(f"  {time.time() - t0:4.0f}s many penguins: {r[0]:.2f}", flush=True)
    return r[1], r[2]


if __name__ == "__main__":
    move, h, a, L, budget = sys.argv[1], *map(int, sys.argv[2:6])
    servo = sys.argv[6] if len(sys.argv) > 6 else "scs"
    d = design(h, a, L, servo)
    poses, T = learn(d, move, budget, verbose=len(sys.argv) > 7)
    b = Bench(d, robots=100, seed=999)
    ok, S, c = judge(b, move, poses, T)
    np.savez("/tmp/" + "_".join(["m", *sys.argv[1:5], servo]) + ".npz", poses=poses, T=T)
    print(f"{move:7s} hip {h} ankle {a} flipper {L} {servo}: {ok.mean():.0%} of 100 new penguins, {T.sum():.1f} s", flush=True)
