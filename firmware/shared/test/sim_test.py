# SPDX-License-Identifier: MIT
"""Run the robot's real body code against the simulated penguin.

    cmake -S firmware/shared -B build -G Ninja && cmake --build build
    uv run --no-project --python 3.13 --with mujoco,numpy firmware/shared/test/sim_test.py build

The code under test is the same C++ that goes on the chip. Only the motors, the
sensors and the floor are simulated, with the model from training/rl, whose head
and flippers move. Add "simple" to use the older model from training/waddle,
which has none. That one also runs on older versions of Python.
"""
import ctypes as C
import multiprocessing
import pathlib
import sys

import mujoco
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[3]
SIMPLE = "simple" in sys.argv
sys.path += [str(ROOT / p) for p in ("training/waddle", "training/rl/src", "firmware/tools")]
import policy_file

LEGS = [f"{side}_{j}" for side in ("left", "right") for j in ("hip_roll", "hip_pitch", "ankle")]
EXTRAS = ["head_yaw", "left_flipper", "right_flipper"]
# In the model a positive flipper angle swings back. In the firmware it lifts forward.
SIGN = np.array([1, 1, 1, 1, 1, 1, 1, -1, -1.0])


def model_xml(mass, grip):
    if SIMPLE:
        from waddle import xml
        text = xml(mass=mass, mu=grip).replace('<freejoint/>', '<freejoint/><site name="imu" pos="0 0 .04"/>')
        return text.replace('</mujoco>', '<sensor><gyro name="gyro" site="imu"/><accelerometer name="accel" '
                            'site="imu"/></sensor></mujoco>')
    import tomllib
    from penguin_rl.model import build_xml
    cfg = tomllib.loads((ROOT / "training/rl/penguin.toml").read_text())
    cfg["body"]["total_mass"] = mass
    text = build_xml(cfg).replace('friction=".8 ', f'friction="{grip} ')
    return text.replace('<gyro name="gyro" site="imu"/>',
                        '<gyro name="gyro" site="imu"/><accelerometer name="accel" site="imu"/>')


STATES = "starting relaxed standing-up standing walking resting stopped".split()
RELAX, STAND, WALK, REST = range(4)
FELL, OVERLOAD, LOST, IMU, HOT, BATTERY = 1, 2, 4, 8, 16, 32
FLAP = 1
STALL = 0.226

lib = C.CDLL(str(next(pathlib.Path(sys.argv[1]).glob("libpenguin_sim.*"))))
lib.pg_begin.restype = C.c_char_p
lib.pg_begin.argtypes = [C.c_char_p, C.c_size_t]
fp = C.POINTER(C.c_float)
lib.pg_imu.argtypes = [fp, fp, C.c_float]
lib.pg_tick.argtypes = [C.c_uint32, fp, fp, fp, C.c_int, C.c_float, C.c_int, C.c_int,
                        C.c_float, C.c_float, C.c_float, C.c_int, C.c_int,
                        fp, C.POINTER(C.c_int), C.POINTER(C.c_int)]
vec = lambda a: np.asarray(a, np.float32).ctypes.data_as(fp)


class Sim:
    def __init__(self, policy=None, mass=0.40, grip=0.8, noise=True, seed=0):
        self.m = mujoco.MjModel.from_xml_string(model_xml(mass, grip))
        self.m.opt.timestep = 0.002
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        names = [] if SIMPLE else LEGS + EXTRAS
        self.n = len(names) or 6
        self.q = [self.m.joint(j).qposadr[0] for j in names] or list(range(7, 13))
        self.act = [self.m.actuator(j).id for j in names] or list(range(6))
        self.gain = self.m.actuator_gainprm.copy(), self.m.actuator_biasprm.copy()
        why = lib.pg_begin(policy, len(policy or b""))
        assert why is None, why
        self.rng = np.random.default_rng(seed)
        self.noise = 1.0 if noise else 0.0
        self.t, self.ticks = 0.0, 0
        self.missing, self.celsius, self.volts = 0, 30.0, 7.8
        self.pending, self.torque, self.state = np.zeros(9), 0, "starting"
        self.faults, self.push = 0, None
        self.head, self.flaps = 0.0, 0
        self.reached = np.zeros(9)
        self.tightest = np.zeros(2)  # pitch plus ankle, and both legs inward, in degrees

    def power(self, on):
        g, b = self.gain
        self.m.actuator_gainprm[:] = g if on else 0
        self.m.actuator_biasprm[:] = b if on else 0

    def run(self, seconds, mode=None, forward=0.0, turn=0.0, until=None, held=False):
        yaw, n = 0.0, self.n
        for _ in range(int(seconds * 50)):
            q = np.zeros(9)
            q[:n] = self.d.qpos[self.q] * SIGN[:n]
            self.reached = np.maximum(self.reached, np.abs(q))
            load = np.clip(4 * (self.pending - q) / STALL, -1, 1) if self.torque else np.zeros(9)
            # All legs answer every time, head and flippers take turns.
            answering = 63 | (64 << self.ticks % 3 if n == 9 else 0)
            self.ticks += 1
            target = np.zeros(9, np.float32)
            torque, faults = C.c_int(), C.c_int()
            state = lib.pg_tick(int(self.t * 1000 + 0.5), vec(q), vec(load), vec([self.celsius] * 9),
                                answering & ~self.missing, self.volts, 0, -1 if mode is None else mode,
                                forward, turn, self.head, FLAP if self.flaps else 0, self.flaps,
                                target.ctypes.data_as(fp), C.byref(torque), C.byref(faults))
            self.state, self.faults, self.torque = STATES[state], faults.value, torque.value
            if self.state in ("standing", "walking", "resting"):
                deg = np.degrees(target)
                self.tightest = np.maximum(self.tightest, [max(abs(deg[1] + deg[2]), abs(deg[4] + deg[5])),
                                                           deg[3] - deg[0]])
            for k in range(10):  # 2 ms physics steps
                if k == 3:       # targets reach the servos about 6 ms after the tick began
                    self.pending = target.astype(float)
                    self.power(self.torque)
                    self.d.ctrl[self.act] = (self.pending * SIGN)[:n]
                self.d.qfrc_applied[:3] = self.push if self.push is not None else 0
                if held:  # a person holds it still and upright
                    gyro, accel = np.zeros(3), np.array([0, 0, 9.81])
                    self.d.qpos[self.q] = (self.pending * SIGN)[:n]
                else:
                    mujoco.mj_step(self.m, self.d)
                    gyro, accel = self.d.sensor("gyro").data, self.d.sensor("accel").data
                yaw += gyro[2] * 0.002
                if k % 2 == 1:   # about 200 Hz
                    g = gyro + self.noise * (self.rng.normal(size=3) * 0.002 + [0.03, -0.02, 0.01])
                    a = accel / 9.81 + self.noise * self.rng.normal(size=3) * 0.02
                    lib.pg_imu(vec(g), vec(a), 0.004)
            self.t += 0.02
            if until and self.state == until:
                break
        return yaw

    def upright(self):
        q = self.d.qpos
        return 1 - 2 * (q[4] ** 2 + q[5] ** 2) > 0.8

    def x(self):
        return self.d.qpos[0] * 100


results = []


def report(name, ok, note):
    results.append((bool(ok), name, note))


def stand(**k):
    s = Sim(**k)
    # A person holds it upright until it chirps that it is standing.
    s.run(2, RELAX, held=True)
    s.run(4, STAND, held=True)
    s.d.qpos[2] = 0.0645  # set down on the floor
    s.run(2, STAND)
    return s


def walks(mass, grip):
    s = stand(mass=mass, grip=grip)
    x = s.x()
    yaw = np.degrees(s.run(20, WALK, forward=0.05))
    report(f"built-in gait, {mass:.2f} kg, grip {grip}", s.state == "walking" and s.upright() and s.x() - x > 2,
           f"{s.state}, {s.x() - x:.0f} cm in 20 s, drifts {yaw:.0f} degrees")


def turns(turn):
    s = stand()
    yaw = np.degrees(s.run(15, WALK, turn=turn))
    report(f"built-in gait, turn {turn:+}", s.state == "walking" and yaw * turn > 20,
           f"{s.state}, {yaw:.0f} degrees in 15 s")


def curve():
    for turn in (0.25, -0.25):
        s = stand()
        yaw = np.degrees(s.run(15, WALK, forward=0.05, turn=turn))
        report(f"built-in gait, forward with turn {turn:+}", s.state == "walking" and yaw * turn > 1,
               f"{s.state}, {yaw:.0f} degrees in 15 s")


def busy_head(walk):
    s = stand()
    s.reached[:] = 0
    for i in range(6):  # look around and flap the whole time
        s.head, s.flaps = 0.5 * (-1) ** i, s.flaps + 1
        s.run(2.5, WALK if walk else STAND, forward=0.05 if walk else 0)
    moved = np.degrees(s.reached[6:])
    report(f"looking around and flapping while {'walking' if walk else 'standing'}",
           s.state == ("walking" if walk else "standing") and s.upright() and moved.min() > 20,
           f"{s.state}, head reached {moved[0]:.0f} and flippers {moved[1]:.0f} degrees")


def nudge():
    s = stand()
    s.push = np.array([0.15, 0, 0])
    s.run(0.3, STAND)
    s.push = None
    s.run(4, STAND)
    report("nudged while standing", s.state == "standing" and s.upright(), s.state)


def stop_and_sit():
    s = stand()
    s.run(5, WALK, forward=0.05)
    s.run(5, STAND)
    report("stop after walking", s.state == "standing" and s.upright(), s.state)
    s.run(4, REST)
    report("told to sit: stands and warns first", s.state == "resting" and s.upright(), s.state)
    s.run(4, REST)
    report("then motors off", s.state == "relaxed" and not s.torque,
           f"{s.state}, {'still upright' if s.upright() else 'tips over, as expected'}")


def fall():
    s = stand()
    s.run(3, WALK, forward=0.05)
    s.push = np.array([0, 1.5, 0])
    t0 = s.t
    s.run(3, WALK, forward=0.05, until="stopped")
    s.push = None
    report("pushed over", s.faults & FELL and not s.torque,
           f"motors off {1000 * (s.t - t0):.0f} ms after the push began")
    # The servos' own steps are 0.3 degrees, so allow two of them.
    report("legs keep clear while falling", s.tightest[0] <= 30.6 and s.tightest[1] <= 1.6,
           f"pitch plus ankle reached {s.tightest[0]:.0f} of 30 degrees")
    s.run(5, WALK, forward=0.05)
    report("lying down, still told to walk", not s.torque, s.state)


def battery():
    s = stand()
    s.run(3, WALK, forward=0.05)
    s.volts = 6.5
    s.run(15, WALK, forward=0.05)
    report("battery runs low while walking", s.state == "resting" and s.upright(), "stops and stands")
    s.run(20, WALK, forward=0.05)
    report("then motors off for good", s.state == "relaxed" and not s.torque, s.state)


def silent_head():
    s = stand()
    s.run(3, WALK, forward=0.05)
    s.run(3)
    report("head chip goes silent", s.state == "standing" and s.upright(), s.state)


def lost_leg():
    s = stand()
    s.run(3, WALK, forward=0.05)
    s.missing = 1 << 2
    s.run(0.5, WALK, forward=0.05)
    report("a leg servo stops answering", s.faults & LOST and not s.torque, s.state)


def balancing_policy():
    s = stand(policy=policy_file.demo())
    s.run(5, STAND)
    report("hand-made balancing policy", s.state == "standing" and s.upright(), s.state)


def same_sums():  # the chip's sums must match numpy's, for files from either writer
    rng = np.random.default_rng(3)
    sizes = [policy_file.OBS, 64, 64, policy_file.ACT]
    net = [(rng.normal(size=(o, i)) / i ** 0.5, rng.normal(size=o) * 0.1) for i, o in zip(sizes, sizes[1:])]
    for kind in policy_file.ACTIVATIONS:
        data = policy_file.pack(net, kind, 1.6, [0.5] * 6, policy_file.STAND, np.zeros(29), np.ones(29))
        why = lib.pg_begin(data, len(data))
        report(f"64-64 {kind} network gives numpy's answer", why is None, why or "same")
    import tempfile
    from penguin_rl.policy_file import Policy
    path = pathlib.Path(tempfile.mkdtemp()) / "policy.bin"
    Policy(net, rng.normal(size=29), rng.uniform(0.5, 2, 29), [0.4] * 6, policy_file.STAND, 1.6).save(
        path, rng.normal(size=29))
    data = path.read_bytes()
    why = lib.pg_begin(data, len(data))
    report("file written by training/rl loads", why is None, why or "same")


JOBS = [(walks, m, g) for m in (0.36, 0.42, 0.46) for g in (0.5, 0.8, 1.1)]
JOBS += [(turns, 0.5), (turns, -0.5), (curve,)]
JOBS += [] if SIMPLE else [(busy_head, True), (busy_head, False)]
JOBS += [(f,) for f in (nudge, stop_and_sit, fall, battery, silent_head, lost_leg, balancing_policy, same_sums)]


def job(i):  # each runs in a process of its own, because the C++ side holds one penguin
    results.clear()
    JOBS[i][0](*JOBS[i][1:])
    return list(results)


if __name__ == "__main__":
    good = total = 0
    with multiprocessing.Pool(4) as pool:
        for group in pool.imap(job, range(len(JOBS))):
            for ok, name, note in group:
                good, total = good + ok, total + 1
                print(("ok      " if ok else "FAILED  ") + f"{name}: {note}", flush=True)
    print(f"{good} of {total} passed")
    sys.exit(good != total)
