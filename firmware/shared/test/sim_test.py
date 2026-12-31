# SPDX-License-Identifier: MIT
"""Run the robot's real body code against the simulated penguin.

    cmake -S firmware/shared -B build -G Ninja && cmake --build build
    uv run --no-project --python 3.13 --with 'mujoco~=3.11.0,numpy' firmware/shared/test/sim_test.py build

Keep the MuJoCo version the same as in training/rl/pyproject.toml. Version 4.2 finds more
points where a curved sole touches the floor, and the penguin then turns more slowly.

The code under test is the same C++ that goes on the chip. Only the motors, the
sensors and the floor are simulated, with the model from training/rl. It has the
body from the 3D design and HD-1910 servos in the legs.

Add "small" for the earlier plan, with nine SCS0009 servos and a body of simple
shapes. Add "simple" for the same servos on the older model from training/waddle,
which has no head or flippers and also runs on older versions of Python.
"""
import ctypes as C
import multiprocessing
import pathlib
import sys

import mujoco
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[3]
SIMPLE = "simple" in sys.argv
SMALL = SIMPLE or "small" in sys.argv
# The trained walk to test. Name another .bin file on the command line to test that instead.
WALK_FILE = pathlib.Path(next((a for a in sys.argv[2:] if a.endswith(".bin")),
                              ROOT / f"training/rl/policies/{'walk-v3' if SMALL else 'walk-hd1910'}.bin"))
sys.path += [str(ROOT / p) for p in ("training/waddle", "training/rl/src", "firmware/tools")]
import policy_file

LEGS = [f"{side}_{j}" for side in ("left", "right") for j in ("hip_roll", "hip_pitch", "ankle")]
EXTRAS = ["head_yaw", "left_flipper", "right_flipper"]
# In the small model a positive flipper angle swings back. In the firmware it lifts forward.
SIGN = np.array([1, 1, 1, 1, 1, 1, 1, -1, -1.0]) if SMALL else np.ones(9)
# What the penguin weighs in kg: lightest, expected, heaviest.
MASSES = (0.38, 0.415, 0.45) if SMALL else (0.425, 0.45, 0.475)
MASS = MASSES[1]
FAST = 0.1 if SMALL else 0.06  # m/s, about the most that anyone may ask for
if SIMPLE:
    SERVO = dict(stall_torque=0.226, torque_limit=0.226, stiffness=4.0, no_load_speed=10.5, load_friction=0.0)
else:
    from penguin_rl import config
    CFG = config.load(None if SMALL else "hd1910")
    SERVO = CFG["servo"]
    if SMALL:
        CFG["body"]["total_mass"] = MASS
HIPS = 0.0635  # above the floor, in every model
EXTRA_STALL, EXTRA_SPEED = 0.226, 10.5  # the head and flippers keep the SCS0009


def model_xml(mass, grip):
    if SIMPLE:
        from waddle import xml
        text = xml(mass=mass, mu=grip).replace('<freejoint/>', '<freejoint/><site name="imu" pos="0 0 .04"/>')
        return text.replace('</mujoco>', '<sensor><gyro name="gyro" site="imu"/><accelerometer name="accel" '
                            'site="imu"/></sensor></mujoco>')
    import copy
    from penguin_rl.model import build_xml
    cfg = copy.deepcopy(CFG)
    cfg["body"]["total_mass"] = mass  # used by the simple shapes only
    text = build_xml(cfg).replace('friction=".8 ', f'friction="{grip} ')
    return text.replace('<gyro name="gyro" site="imu"/>',
                        '<gyro name="gyro" site="imu"/><accelerometer name="accel" site="imu"/>')


STATES = "starting relaxed standing-up standing walking resting stopped fallen getting-up sitting-down seated".split()
RELAX, STAND, WALK, REST, SIT = range(5)
FELL, OVERLOAD, LOST, IMU, HOT, BATTERY = 1, 2, 4, 8, 16, 32
FLAP = 1

lib = C.CDLL(str(next(pathlib.Path(sys.argv[1]).glob(f"libpenguin_sim{'_small' if SMALL else ''}.*"))))
lib.pg_begin.restype = C.c_char_p
lib.pg_begin.argtypes = [C.c_char_p, C.c_size_t]
fp = C.POINTER(C.c_float)
lib.pg_imu.argtypes = [fp, fp, C.c_float]
lib.pg_tick.argtypes = [C.c_uint32, fp, fp, fp, C.c_int, C.c_float, C.c_int, C.c_int,
                        C.c_float, C.c_float, C.c_float, C.c_int, C.c_int,
                        fp, C.POINTER(C.c_int), C.POINTER(C.c_int)]
lib.pg_effort.restype = lib.pg_drive_limit.restype = C.c_float
lib.pg_balance.argtypes = [C.c_float]
lib.pg_step.argtypes = [C.c_uint32, fp, fp, fp, C.c_int, C.c_float, C.c_float, fp]
if not SMALL:  # the simulated leg servos get the limit that the firmware sets
    SERVO["torque_limit"] = SERVO["stall_torque"] * lib.pg_drive_limit()
vec = lambda a: np.asarray(a, np.float32).ctypes.data_as(fp)


class Sim:
    def __init__(self, policy=None, mass=MASS, grip=0.8, noise=True, seed=0, delay_ms=6, stiffness=None):
        self.m = mujoco.MjModel.from_xml_string(model_xml(mass, grip))
        self.m.opt.timestep = 0.002
        self.d = mujoco.MjData(self.m)
        if not SMALL:
            scale = mass / self.m.body_mass.sum()
            self.m.body_mass[:] *= scale
            self.m.body_inertia[:] *= scale
            for j in EXTRAS:
                self.m.actuator_forcerange[self.m.actuator(j).id] = -EXTRA_STALL, EXTRA_STALL
                self.m.dof_damping[self.m.joint(j).dofadr[0]] = EXTRA_STALL / EXTRA_SPEED
            mujoco.mj_setConst(self.m, self.d)
        self.stiff = stiffness or SERVO["stiffness"]
        self.strength, self.load_friction = 1.0, SERVO["load_friction"]
        mujoco.mj_forward(self.m, self.d)
        names = [] if SIMPLE else LEGS + EXTRAS
        self.n = len(names) or 6
        self.q = [self.m.joint(j).qposadr[0] for j in names] or list(range(7, 13))
        self.act = [self.m.actuator(j).id for j in names] or list(range(6))
        for j in self.act[:6]:
            self.m.actuator_gainprm[j, 0], self.m.actuator_biasprm[j, 1] = self.stiff, -self.stiff
        self.v = [self.m.joint(j).dofadr[0] for j in names[:6]]
        self.friction = self.m.dof_frictionloss[self.v].copy()
        self.pushes, self.steps = np.zeros(6), 0  # of the leg motors, squared, for the real heat
        self.gain = self.m.actuator_gainprm.copy(), self.m.actuator_biasprm.copy()
        self.hard, self.longest = np.zeros(2), 0.0  # seconds a flipper pushed above 80% drive
        self.all_rub = False  # gears of the head and flippers rub harder under load too
        self.policy = policy  # the C++ side reads from these bytes, so they must stay alive
        self.delay = delay_ms // 2  # physics steps from reading the sensors to moving the servos
        why = lib.pg_begin(policy, len(policy or b""))
        assert why is None, why
        self.rng = np.random.default_rng(seed)
        self.noise = 1.0 if noise else 0.0
        self.t, self.ticks = 0.0, 0
        self.missing, self.celsius, self.volts = 0, 30.0, 7.8
        self.pending, self.torque, self.state = np.zeros(9), 0, "starting"
        self.faults, self.push = 0, None
        self.head, self.flaps = 0.0, 0
        self.drift = 0.0  # rad/s, how far the gyro has wandered since it was switched on
        self.reached = np.zeros(9)
        self.tightest = np.zeros(2)  # pitch plus ankle, and both legs inward, in degrees

    def swap(self, model, strength=1.0):
        """Use another body model with the same joints. Its battery makes the motors this strong."""
        self.m, self.d, self.strength = model, mujoco.MjData(model), strength
        self.v = [model.joint(j).dofadr[0] for j in LEGS + EXTRAS]
        self.friction = model.dof_frictionloss[self.v].copy()
        self.gain = model.actuator_gainprm.copy(), model.actuator_biasprm.copy()
        self.all_rub = True
        mujoco.mj_forward(model, self.d)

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
            load = np.zeros(9)  # a servo reports its drive, which follows how far off target it is
            if self.torque:
                most = SERVO["torque_limit"] / SERVO["stall_torque"]
                kp = self.gain[0][self.act, 0]
                load[:6] = np.clip(kp[:6] * (self.pending - q)[:6] / (self.strength * SERVO["stall_torque"]), -most, most)
                if n == 9:
                    load[6:] = np.clip(kp[6:] * (self.pending - q)[6:] / (self.strength * EXTRA_STALL), -1, 1)
            hard = np.abs(load[7:]) > 0.8  # flippers: how long without a break
            self.hard = np.where(hard, self.hard + 0.02, 0)
            self.longest = max(self.longest, self.hard.max())
            # All legs answer every time, head and flippers take turns.
            both_flippers = self.state in ("getting-up", "sitting-down")
            answering = 63 | (384 if both_flippers else 64 << self.ticks % 3 if n == 9 else 0)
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
                if k == self.delay:
                    self.pending = target.astype(float)
                    self.power(self.torque)
                    self.d.ctrl[self.act] = (self.pending * SIGN)[:n]
                self.d.qfrc_applied[:3] = self.push if self.push is not None else 0
                if held:  # a person holds it still and upright
                    gyro, accel = np.zeros(3), np.array([0, 0, 9.81])
                    self.d.qpos[self.q] = (self.pending * SIGN)[:n]
                else:
                    if self.v:  # gears rub harder the harder they are pushed. As in training/rl deploy.py
                        rub = 9 if self.all_rub else 6
                        slow = np.full(rub, self.strength * SERVO["stall_torque"] / SERVO["no_load_speed"])
                        slow[6:] = self.strength * EXTRA_STALL / EXTRA_SPEED
                        push = np.abs(self.d.actuator_force[self.act[:rub]] - slow * self.d.qvel[self.v[:rub]])
                        self.m.dof_frictionloss[self.v[:rub]] = self.friction[:rub] + self.load_friction * push
                        self.pushes += push[:6] ** 2
                        self.steps += 1
                    mujoco.mj_step(self.m, self.d)
                    gyro, accel = self.d.sensor("gyro").data, self.d.sensor("accel").data
                yaw += gyro[2] * 0.002
                if k % 2 == 1:   # about 200 Hz
                    g = gyro + self.noise * (self.rng.normal(size=3) * 0.002 + [0.03, -0.02, 0.01]) + self.drift
                    a = accel / 9.81 + self.noise * self.rng.normal(size=3) * 0.02
                    lib.pg_imu(vec(g), vec(a), 0.004)
            self.t += 0.02
            if until and self.state == until:
                break
        return yaw

    def upright(self):
        q = self.d.qpos
        return 1 - 2 * (q[4] ** 2 + q[5] ** 2) > 0.8

    def heat(self):
        """The hardest-working leg motor's average push since the last call, 1 = what it can keep up."""
        worst = (self.pushes.max() / max(self.steps, 1)) ** 0.5 / SERVO["rated_torque"]
        self.pushes[:], self.steps = 0, 0
        return worst

    def x(self):
        return self.d.qpos[0] * 100


results = []


def report(name, ok, note):
    results.append((bool(ok), name, note))


def stand(**k):
    return set_down(Sim(**k))


def set_down(s):
    # A person holds it upright until it chirps that it is standing.
    s.run(2, RELAX, held=True)
    s.run(4, STAND, held=True)
    s.d.qpos[2] = HIPS + 0.001  # set down on the floor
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


def trained():
    return WALK_FILE.read_bytes()


def effort():
    return max(lib.pg_effort(i) for i in range(6))


def same_as_training():  # the same inputs must give the same targets as training's own rehearsal
    from penguin_rl.deploy import Rehearsal
    from penguin_rl.policy_file import Policy
    policy = Policy.load(WALK_FILE)
    data, out, ms = trained(), np.zeros(6, np.float32), 0
    assert lib.pg_begin(data, len(data)) is None

    def step(gyro, up, q, mode, forward=0.0, turn=0.0):
        nonlocal ms
        ms += 20
        return STATES[lib.pg_step(ms, vec(gyro), vec(up), vec(q), mode, forward, turn, out.ctypes.data_as(fp))]

    for _ in range(100):
        step([0] * 3, [0, 0, 1], policy.default_pose, RELAX)
    while step([0] * 3, [0, 0, 1], policy.default_pose, STAND) != "standing":
        pass
    sim, seen, worst = Rehearsal(CFG, policy), [], 0
    look = sim.observation
    sim.observation = lambda *a: seen.append(look(*a)) or seen[-1]
    orders = [(0, 0), (0.05, 0), (0.06, 0.3), (0, 0), (0, -0.5), (-0.05, 0), (0, 0.5), (0, 0)]
    for i in range(1600):
        go = orders[i // 100 % 8]
        sim.tick(*go)
        o = seen[-1]
        step(o[:3], -o[3:6], sim.last_angles, WALK if any(go) else STAND, *go)
        worst = max(worst, np.degrees(np.abs(out - sim.target).max()))
    report("trained walk, same targets as the training code", worst < 0.15,
           f"at most {worst:.2f} degrees apart in 32 s of standing, walking and turning")


def straight(delay):
    s = stand(policy=trained(), delay_ms=delay)
    yaw = np.degrees(s.run(20, WALK, forward=0.05))
    report(f"trained walk told to go straight, {delay} ms delay", s.state == "walking" and abs(yaw) < 25,
           f"{s.state}, ends {yaw:.0f} degrees off course after 20 s")


# How hard a floor resists a foot turning on the spot, in metres. Nobody has measured it: these are
# estimates for the hardest indoor floor the penguin is meant for, and for carpet.
HARD_FLOOR, CARPET = 0.003, 0.005


def readiness():
    """Is the trained walk fit for a real robot? The delay between reading the sensors and
    the motors moving isn't known yet, so it has to stay calm at all of them. It also has to
    do at least half of what it is told, because a walk that only shuffles is calm too."""
    fit = True
    for ms, twist in [(ms, HARD_FLOOR) for ms in (2, 6, 10, 14, 18)] + [(ms, CARPET) for ms in (2, 10, 18)]:
        s, effort_standing = Sim(policy=trained(), delay_ms=ms), 0.0
        s.m.geom_friction[:, 1] = twist
        set_down(s)
        heat = []
        if s.state == "standing":
            s.heat()
            s.run(30, STAND)
            effort_standing, heat = effort(), [s.heat()]
        cm = left = right = effort_walking = 0.0
        if s.state == "standing":
            x, y = s.d.qpos[:2]
            w, i, j, k = s.d.qpos[3:7]
            ahead = np.array([1 - 2 * (j * j + k * k), 2 * (i * j + w * k)])
            s.run(20, WALK, forward=0.05)  # asked for 100 cm
            cm = 100 * float(ahead @ (s.d.qpos[0] - x, s.d.qpos[1] - y)) / np.hypot(*ahead)
            effort_walking = effort()
            heat.append(s.heat())
        if s.state == "walking":
            left = np.degrees(s.run(10, WALK, turn=0.5))  # asked for 286 degrees
        if s.state == "walking":
            right = -np.degrees(s.run(10, WALK, turn=-0.5))
            heat.append(s.heat())
        ok = (s.state == "walking" and effort_standing < 0.5 and max(effort_walking, effort()) < 1.2
              and cm >= 50 and min(left, right) >= 143)
        fit &= ok or twist == CARPET  # carpet is only information
        results.append((None, f"{ms:2} ms delay, {'carpet' if twist == CARPET else 'hard floor'}", f"{'good' if ok else 'NOT GOOD ENOUGH'}: {s.state}, {cm:.0f} cm ahead in 20 s, "
                        f"turns {left:.0f} left and {right:.0f} right in 10 s, effort {effort_standing:.1f} standing, "
                        f"{effort_walking:.1f} walking, {effort():.1f} after turning, true motor push "
                        + " ".join(f"{h:.2f}" for h in heat)))
    marked = policy_file.unpack(trained())["cleared"]
    report("the trained walk is only marked for a real robot if it is fit", fit or not marked,
           f"{'fit' if fit else 'not fit'}, {'marked as cleared' if marked else 'marked as simulation only'}")


def built_in_delays(ms):
    s = stand(delay_ms=ms)
    s.run(20, STAND)
    calm = effort()
    s.run(20, WALK, forward=0.05)
    report(f"built-in gait, {ms} ms delay", s.state == "walking" and s.upright(),
           f"{s.state}, effort {calm:.1f} standing, {effort():.1f} walking")


def trained_walk(mass, grip, forward, turn):
    s = stand(policy=trained(), mass=mass, grip=grip)
    x, y = s.d.qpos[:2]
    yaw = np.degrees(s.run(20, WALK, forward=forward, turn=turn))
    far = 100 * np.hypot(s.d.qpos[0] - x, s.d.qpos[1] - y)
    good = s.state == "walking" and s.upright() and (abs(yaw) > 60 and yaw * turn > 0 if turn else far > 15)
    report(f"trained walk {forward:+.2f} m/s {turn:+.1f} rad/s, {mass:.2f} kg, grip {grip}", good,
           f"{s.state}, {far:.0f} cm and {yaw:.0f} degrees in 20 s, effort {effort():.1f}")


def trained_drift(drift):
    s = stand(policy=trained())
    s.drift = drift
    s.run(30, WALK, forward=0.05)
    s.run(10, STAND)
    report(f"trained walk, gyro wandered by {drift:+} rad/s", s.state == "standing" and s.upright(), s.state)


def trained_standing():
    s = stand(policy=trained())
    s.run(60, STAND)
    report("trained walk, standing for a minute", s.state == "standing" and s.upright() and not s.faults,
           f"{s.state}, effort {effort():.1f}")


def varied(group):
    """Eight penguins that each differ from the plan, because no real part has been measured."""
    fine, hardest, why = 0, 0.0, []
    for seed in range(8 * group, 8 * group + 8):
        rng = np.random.default_rng(1000 + seed)
        s = Sim(policy=trained(), mass=rng.uniform(MASSES[0], MASSES[2]), grip=rng.uniform(0.35, 1.3), seed=seed,
                delay_ms=int(rng.choice([2, 6, 10, 14, 18])), stiffness=rng.uniform(2, 8))
        s.strength = rng.uniform(0.75, 1.2)
        s.load_friction *= rng.uniform(0.6, 1.4)
        s.m.actuator_forcerange[s.act[:6]] *= s.strength
        s.m.dof_damping[s.v] *= s.strength
        s.m.dof_armature[s.v] *= rng.uniform(0.5, 2)  # how heavy the turning gears feel
        s.m.body_ipos[1] += rng.uniform(-0.004, 0.004, 3)
        s.m.geom_friction[:, 1] = np.exp(rng.uniform(*np.log([0.0002, 0.007])))  # smooth floor to carpet
        mujoco.mj_setConst(s.m, mujoco.MjData(s.m))
        s.drift = rng.uniform(-0.01, 0.01)
        set_down(s)
        for go in ((0, 0), (0.05, 0), (FAST, 0), (-0.05, 0), (0, 0.5), (0, -0.5), (0.05, 0.3), (0, 0)):
            s.heat()
            s.run(8, WALK if any(go) else STAND, *go)
            hardest = max(hardest, s.heat())
            if s.state != ("walking" if any(go) else "standing"):
                why.append(f"{s.state} after {go}")
                break
        else:
            fine += 1
    report(f"trained walk, 8 varied penguins, group {group}", fine == 8,
           f"{fine} did everything they were told, hardest motor push {hardest:.2f} " + "; ".join(why))


def balance_trim(mm):
    """The weight sits this many mm too far forward, and the owner has typed that in."""
    fine = {}
    for typed in (0, mm):
        s = Sim(policy=trained())
        s.m.body_ipos[1, 0] += mm / 1000 * s.m.body_mass.sum() / s.m.body_mass[1]
        mujoco.mj_setConst(s.m, mujoco.MjData(s.m))
        lib.pg_balance(typed)
        set_down(s)
        s.run(12, WALK, forward=0.05)
        fine[typed] = s.state == "walking"
    report(f"trained walk, weight {mm:+} mm off balance", fine[mm],
           f"with the trim it {'walks' if fine[mm] else 'falls'}, without it {'walks' if fine[0] else 'falls'}")


def trained_switching(seed):
    s = stand(policy=trained(), seed=seed)
    rng = np.random.default_rng(seed)
    for _ in range(20):
        go = [(0, 0), (0.05, 0), (FAST, 0), (-0.05, 0), (0, 0.5), (0, -0.5), (0.05, 0.3)][rng.integers(7)]
        s.head, s.flaps = rng.uniform(-0.7, 0.7), s.flaps + 1
        s.run(rng.uniform(0.3, 3), WALK if any(go) else STAND, *go)
        if s.state not in ("standing", "walking"):
            break
    s.run(3, STAND)
    report(f"trained walk, 20 changes of order while looking around, run {seed}",
           s.state == "standing" and s.upright(), s.state)


def trained_pushes(walk):
    # Short shoves on the body from eight sides, harder each time.
    held = 0
    for newton in (0.2, 0.4, 0.6, 0.8, 1.0):
        fine = 0
        for a in np.arange(8) * np.pi / 4:
            s = stand(policy=trained())
            go = dict(mode=WALK, forward=0.05) if walk else dict(mode=STAND)
            s.run(2, **go)
            s.push = newton * np.array([np.cos(a), np.sin(a), 0])
            s.run(0.2, **go)
            s.push = None
            s.run(3, **go)
            fine += s.state in ("standing", "walking") and s.upright()
            if s.state == "stopped" and s.torque:
                fine = -99
        if fine < 8:
            break
        held = newton
    report(f"trained walk, shoved for 0.2 s while {'walking' if walk else 'standing'}", held >= 0.2,
           f"stays up from all 8 sides at {held} N" + ("" if fine == 8 else f", {fine} of 8 at {newton} N"))


def heating():
    s = stand(policy=trained())
    log = {}
    for _ in range(1000):  # an invented motor that warms by 0.5 degrees a second
        s.celsius += 0.05
        s.run(0.1, WALK, forward=0.05)
        for name, now in (("warns", s.faults & 2048), ("stops walking", s.state != "walking"),
                          ("asks to be held", s.state == "resting"), ("lets go", not s.torque)):
            if now:
                log.setdefault(name, s.celsius)
        if not s.torque:
            break
        assert s.upright()
    report("legs heat up while walking", list(log) == ["warns", "stops walking", "asks to be held", "lets go"]
           and log["lets go"] < 68, ", ".join(f"{k} at {v:.0f}" for k, v in log.items()))


JOBS = [] if SIMPLE else [(same_as_training,), (trained_standing,), (heating,), (readiness,), (trained_pushes, True),
                          (trained_pushes, False)] + [(trained_switching, k) for k in range(6)]
JOBS += [] if SMALL else [(varied, k) for k in range(6)] + [(balance_trim, mm) for mm in (-4, 3)]
JOBS += [] if SIMPLE else [(trained_drift, 0.01), (trained_drift, -0.01)]
JOBS += [] if SIMPLE else [(trained_walk, m, g, 0.05, 0.0) for m in MASSES for g in (0.5, 0.8, 1.1)]
JOBS += [] if SIMPLE else [(trained_walk, MASS, 0.8, f, t) for f, t in
                           ((FAST, 0.0), (-0.05, 0.0), (0.0, 0.5), (0.0, -0.5), (0.05, 0.3))]
JOBS += [] if SIMPLE else [(straight, ms) for ms in (2, 6, 14)] + [(built_in_delays, ms) for ms in (2, 6, 10, 14)]
JOBS += [(walks, m, g) for m in (MASSES if not SMALL else (0.36, 0.42, 0.46)) for g in (0.5, 0.8, 1.1)]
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
                if ok is not None:  # None is only information
                    good, total = good + ok, total + 1
                print(("        " if ok is None else "ok      " if ok else "FAILED  ") + f"{name}: {note}", flush=True)
    print(f"{good} of {total} passed")
    sys.exit(good != total)
