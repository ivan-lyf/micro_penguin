# SPDX-License-Identifier: MIT
"""Falls, getting up, sitting and rising, with the robot's own code on the simulated penguin.

    uv run --no-project --python 3.13 --with 'mujoco~=3.11.0,numpy' firmware/shared/test/moves_test.py build [penguins]

Every penguin is different. It is set down, shoved over while it walks, and has to get up, take
over with the walk, walk on, sit, rest with its motors off and rise again. Others start lying down.
"""
import collections
import multiprocessing
import sys

import mujoco
import numpy as np

import sim_test as T

COUNT = next((int(a) for a in sys.argv[2:] if a.isdigit()), 60)
MOVES_FILE = T.ROOT / "training/moves/policies/moves.bin"
sys.path.append(str(T.ROOT / "training/moves"))
T.lib.pg_moves.restype = T.C.c_char_p
T.lib.pg_moves.argtypes = [T.C.c_char_p, T.C.c_size_t]
T.lib.pg_up_z.restype = T.C.c_float
T.lib.pg_move_step.argtypes = [T.C.c_uint32, T.fp, T.fp, T.fp, T.C.c_int, T.fp]
SHOVES = {"front": (1, 0), "back": (-1, 0), "left": (0, 1), "right": (0, -1)}
moves = MOVES_FILE.read_bytes()
latest = []  # the penguin of the running trial


def penguin(seed):
    """One random penguin whose whole body can touch the floor, as the moves were trained on."""
    import robot
    from penguin_rl import model as pm
    gyro, plain = '<gyro name="gyro" site="imu"/>', pm.build_xml
    pm.build_xml = lambda c: plain(c).replace(gyro, gyro + '<accelerometer name="accel" site="imu"/>')
    try:
        design = robot.Design(leg=robot.motor(limit=T.lib.pg_drive_limit()))
        base = robot.build(design, dt=0.002)
        m = robot.randomized(design, 1, 7000 + seed, base=base)[0]
    finally:
        pm.build_xml = plain
    leg = m.actuator("left_ankle").id
    rng = np.random.default_rng(seed)
    s = T.Sim(policy=T.trained(), seed=seed, delay_ms=2 * int(rng.integers(0, 10)))
    s.swap(m, m.actuator_forcerange[leg, 1] / T.SERVO["torque_limit"])
    s.load_friction *= rng.uniform(0.5, 1.5)
    s.drift = rng.uniform(-0.01, 0.01)
    why = T.lib.pg_moves(moves, len(moves))
    assert why is None, why
    latest[:] = [s]
    return s, rng


def wait(s, mode, wanted, seconds):
    """Runs until it reaches one of these states. Returns the time, tries and the state."""
    t, tries, was = 0.0, int(s.state == "getting-up"), s.state
    while s.state not in wanted and t < seconds:
        s.run(0.02, mode)
        tries += s.state == "getting-up" and was != "getting-up"
        t, was = t + 0.02, s.state
    return t, tries, s.state


def check_on_feet(s):
    """Has the walk really taken over? Stand, then walk on when told to again."""
    s.run(3, T.STAND)
    if s.state != "standing":
        return f"{s.state} while standing"
    s.run(6, T.WALK, forward=0.05)
    return None if s.state == "walking" and s.upright() else f"{s.state} while walking"


def shoved(job):
    side, seed = job
    s, rng = penguin(seed)
    T.set_down(s)
    s.run(1.5, T.WALK, forward=0.05)
    if s.state != "walking":
        return ("up", side), False, f"{s.state} before the shove", 0, 0
    s.push = np.array([*SHOVES[side], 0]) * rng.uniform(2.5, 3.5)
    s.run(0.25, T.WALK, forward=0.05)
    s.push = None
    s.run(1.5, T.WALK, forward=0.05)
    if s.state in ("walking", "standing"):
        return ("up", side), None, "did not fall", 0, 0
    t, tries, state = wait(s, T.STAND, ("standing", "stopped"), 90)
    if state != "standing":
        return ("up", side), False, f"{state}, faults {s.faults}", t, tries
    why = check_on_feet(s)
    return ("up", side), why is None, why or "", t, tries


def lying(seed):
    """Dropped with limp motors in any position, then told to stand up."""
    s, rng = penguin(10000 + seed)
    q = rng.normal(size=4)
    s.d.qpos[2], s.d.qpos[3:7] = 0.12, q / np.linalg.norm(q)
    s.run(5, T.RELAX)
    if s.state != "relaxed":
        return ("up", "anywhere"), False, f"{s.state} at the start", 0, 0
    if np.degrees(np.arccos(np.clip(T.lib.pg_up_z(), -1, 1))) < 25:
        return ("up", "anywhere"), None, "landed on its feet", 0, 0
    t, tries, state = wait(s, T.STAND, ("standing", "stopped"), 90)
    if state != "standing":
        return ("up", "anywhere"), False, f"{state}, faults {s.faults}", t, tries
    why = check_on_feet(s)
    return ("up", "anywhere"), why is None, why or "", t, tries


def sits(seed):
    s, rng = penguin(20000 + seed)
    T.set_down(s)
    t, _, state = wait(s, T.SIT, ("seated", "stopped", "fallen"), 15)
    if state != "seated":
        return ("sit", ""), False, f"{state}, faults {s.faults}", t, 0
    s.run(10, T.SIT)
    tipped = "" if s.upright() else "tipped over once its motors were off"
    t2, tries, state = wait(s, T.STAND, ("standing", "stopped"), 90)
    if state != "standing":
        return ("sit", ""), False, f"rising: {state}, faults {s.faults} {tipped}", t, tries
    why = check_on_feet(s)
    return ("sit", ""), why is None, (f"rising: {why} " if why else "") + tipped, t2, tries


def same_as_the_document():
    """The robot's targets against training/moves/firmware-interface.md, worked out here again."""
    import policy_file
    p = policy_file.unpack(moves)
    lo, hi = np.radians([-20, -75, -45, -20, -75, -45, -100, -100]), np.radians([20, 30, 45, 20, 30, 45, 180, 180])
    pose, pick = np.radians([0, 0, -5, 0, 0, -5, 0, 0]), [0, 1, 2, 3, 4, 5, 7, 8]
    rng, worst, ticks = np.random.default_rng(5), 0.0, 0
    policy = T.trained()
    T.lib.pg_begin(policy, len(policy))
    T.lib.pg_moves(moves, len(moves))
    q, ms, state, out = np.zeros(9), 0, 0, np.zeros(9, np.float32)
    q[pick] = rng.uniform(lo, hi) * 0.5
    prev, last, act = q.copy(), None, np.zeros(8)
    for k in range(500):
        ms += 20
        busy = state == T.STATES.index("getting-up")
        gyro = rng.normal(0, 2, 3) if busy else np.zeros(3)
        up = rng.normal(size=3) if busy else np.array([1.0, 0, 0.0])
        up /= np.linalg.norm(up)
        target = out[pick].astype(float) if busy else q[pick].copy()
        state = T.lib.pg_move_step(ms, T.vec(gyro), T.vec(up), T.vec(q), 0 if k < 100 else 1, out.ctypes.data_as(T.fp))
        if busy and state == T.STATES.index("getting-up"):
            speed = (q - prev)[pick] / 0.02
            obs = np.concatenate([gyro / 4, -up, (q[pick] - pose) / 0.8, speed / 5, act, [0], (target - pose) / 0.8])
            x = np.clip(obs, -5, 5)
            for i, (w, b) in enumerate(p["layers"]):
                x = w @ x + b
                if i + 1 < len(p["layers"]):
                    x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
            act = np.clip(x, -1, 1)
            want = np.where(act > 0, pose + act * (hi - pose), pose + act * (pose - lo))
            for a in (1, 4):
                want[a + 1] = np.clip(want[a] + want[a + 1], *np.radians([-68, 50])) - want[a]
            inward = max(0, want[3] - want[0] - np.radians(1)) / 2
            want[0], want[3] = want[0] + inward, want[3] - inward
            target += np.clip(0.3 * (want - target), -0.2, 0.2)
            worst, ticks = max(worst, np.abs(target - out[pick]).max()), ticks + 1
        prev = q.copy()
        if busy:
            q[pick] += 0.5 * (out[pick] - q[pick]) + rng.normal(0, 0.01, 8)
    return ticks, np.degrees(worst)


def job(j):
    result = j[0](j[1])
    return *result, latest[0].longest


if __name__ == "__main__":
    ticks, worst = same_as_the_document()
    good = ticks > 200 and worst < 0.02
    print(f"{'ok      ' if good else 'FAILED  '}same targets as the document: at most {worst:.3f} degrees apart in {ticks} ticks")
    jobs = [(shoved, (side, i)) for side in SHOVES for i in range(COUNT)]
    jobs += [(lying, i) for i in range(COUNT)] + [(sits, i) for i in range(COUNT)]
    groups = collections.defaultdict(list)
    with multiprocessing.Pool(5) as pool:
        for name, *rest in pool.imap_unordered(job, jobs, chunksize=2):
            groups[name].append(rest)
    for name in sorted(groups):
        rows = [r for r in groups[name] if r[0] is not None]
        fine = [r for r in rows if r[0]]
        ok = len(fine) >= 0.9 * len(rows) > 0
        good &= ok
        tries = collections.Counter(r[3] for r in fine)
        times = np.percentile([r[2] for r in fine] or [0], [50, 95])
        what = f"fell to the {name[1]}, gets up and walks on" if name[1] in SHOVES else \
               "lying anywhere, told to stand up" if name[0] == "up" else "sits, rests with motors off, rises and walks"
        print(f"{'ok      ' if ok else 'FAILED  '}{what}: {len(fine)} of {len(rows)}, usually {times[0]:.1f} s and nearly always "
              f"under {times[1]:.1f} s, tries {dict(sorted(tries.items()))}, {len(groups[name]) - len(rows)} left out")
        for note, n in collections.Counter(r[1] for r in groups[name] if r[1]).most_common(6):
            print(f"            {n} x {note}")
    longest = max(r[-1] for rows in groups.values() for r in rows)
    calm = longest < 1.6
    print(f"{'ok      ' if calm else 'FAILED  '}longest that a flipper pushed above 80% drive without a break: {longest:.2f} s")
    sys.exit(not (good and calm))
