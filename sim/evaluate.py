"""Replay the saved gait across weights, floor grip and servo strength. Run from this folder."""
import numpy as np
from waddle import run

KGCM = 0.0981
gait = np.load("gait.npy")
for mass in (0.36, 0.40, 0.42, 0.44):
    for grip in (0.5, 0.8, 1.1):
        t, x, y, torque, ok, *_ = run(gait, T=20, mass=mass, mu=grip)
        a = np.abs(torque[:, :3]) / KGCM
        print(f"{mass:.2f} kg grip {grip}: {'walked' if ok else 'fell'} {t:4.1f}s {x*100:3.0f}cm "
              f"rms {np.sqrt((a**2).mean(0)).round(2)} p99 {np.percentile(a, 99, axis=0).round(2)} kg.cm")
for share in (1.0, 0.75, 0.6, 0.45):
    t, x, y, torque, ok, *_ = run(gait, T=20, stall=0.226 * share)
    print(f"servo strength {share:.0%}: {'walked' if ok else 'fell'} {t:4.1f}s {x*100:.0f}cm")

from turn import run as run_turn
steer_gait = np.load("turn.npy")
for mass in (0.36, 0.40, 0.42):
    for steer in (1, -1):
        t, _, yaw, ok, *_ = run_turn(steer_gait, steer, T=15, mass=mass)
        print(f"turn {steer:+d} at {mass:.2f} kg: {'ok' if ok else 'fell'} {np.degrees(yaw):.0f} deg in {t:.0f}s")
