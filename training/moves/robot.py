"""The penguin from the 3D design, able to fall, lie, sit and jump.

Shapes, weights and joints come from mechanical/cad/sim/body.json through training/rl, so both use one robot.
A Design lists what a trial changes: joint travel, motors, supply voltage. Motor figures: hardware/servo-data.md.
"""
import copy
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "rl" / "src"))
from penguin_rl import config, model as pm  # noqa: E402

BODY = "../../mechanical/cad/sim/body.json"     # from training/rl
LEGS = pm.LEG_JOINTS                            # left roll, pitch, ankle, then right
JOINTS = LEGS + pm.EXTRA_JOINTS                 # motors are in this order: legs, head, flippers


@dataclass(frozen=True)
class Servo:
    """Pushes with at most `limit`, and along the line from `stall` at rest to nothing at `speed`."""
    stall: float       # N.m
    limit: float       # N.m, set in the servo to protect gears, wiring and supply
    speed: float       # rad/s without load
    inertia: float     # kg.m2 at the output, mostly the motor behind its gears
    friction: float    # N.m
    stiffness: float   # N.m per rad


# HD-1910: published fits, collected in training/rl/experiments/hd1910.toml. The motor pushes 0.85 N.m at
# standstill on 6 V, but about 35% of any push is lost to friction in the gears. The training adds that loss at
# every step. Here it is taken off the push, which is right when a joint drives and too strict when it only holds.
def hd1910(volts=6.0, limit=0.5, stiffness=4.0, loss=0.35):
    """limit: the servo's own torque limit, as a share of full. 0.5 is planned, 1.0 needs a stronger supply."""
    push = 0.85 * volts / 6 * (1 - loss)
    return Servo(push, push * limit, 9.8 * volts / 6, 1.7e-3, 0.015, stiffness)


SCS0009 = Servo(0.226, 0.226, 10.5, 1.0e-3, 0.010, 2.0)   # inertia, friction and stiffness are guesses


@dataclass(frozen=True)
class Design:
    hip_pitch: tuple = (-75, 30)     # degrees, negative is foot forward
    ankle: tuple = (-45, 45)         # negative is toes up
    roll: float = 20
    flipper: tuple = (-100, 180)     # positive is forward and up
    leg: Servo = field(default_factory=hd1910)
    flip: Servo = SCS0009
    grip: float = 0.8
    flipper_length: float = 0.070    # shoulder to tip
    leg_extra: float = 0.0           # metres added between hip and ankle
    toe_cut: float = 0.0             # metres taken off the front of the sole
    body: str = BODY                 # shapes and weights, exported from the 3D design
    ridge: float = 0.0               # metres a rounded ridge stands out of the back
    belly_cut: bool = False          # True: the feet may also pass the body, as if its lower edge were cut back


def build(d: Design, dt=0.004, face=False) -> mujoco.MjModel:
    cfg = copy.deepcopy(config.load("hd1910"))
    cfg["body"]["file"], cfg["body"]["full_contact"] = d.body, True
    cfg["control"]["physics_hz"] = 1 / dt
    spec = mujoco.MjSpec.from_string(pm.build_xml(cfg))
    for side in ("left", "right"):
        # Openings in the shell must let the shin through. The feet still bump into the body.
        spec.add_exclude(bodyname1="torso", bodyname2=f"{side}_shank")
        if d.belly_cut:
            spec.add_exclude(bodyname1="torso", bodyname2=f"{side}_foot")
        if d.flipper_length < 0.070:      # squeeze the arm below the shoulder, about 0.12 g lighter for each mm
            k, body = d.flipper_length / 0.070, spec.body(f"{side}_flipper")
            for g in body.geoms:
                if g.meshname:
                    spec.mesh(g.meshname).scale = [1, 1, k]; g.pos = np.array(g.pos) * [1, 1, k]
            body.mass -= 0.12 * (0.070 - d.flipper_length); body.ipos = np.array(body.ipos) * [1, 1, k]
        if d.flipper_length > 0.070:
            y = 0.012 if side == "left" else -0.012
            spec.body(f"{side}_flipper").add_geom(
                type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[0, y, -0.03, 0, y, -d.flipper_length + 0.006], size=[0.006, 0, 0],
                contype=1, conaffinity=1, rgba=[.55, .78, .95, 1])
            # The part's weight is fixed in the export, so add the longer arm to it here: 0.12 g for each mm.
            body = spec.body(f"{side}_flipper"); more = 0.12 * (d.flipper_length - 0.070)
            body.ipos = (np.array(body.ipos) * body.mass + more * np.array([0, y, -d.flipper_length + 0.005])) / (body.mass + more)
            body.mass += more
    if d.ridge:
        # The back is 57 mm behind the hips. A capsule up the spine, standing out by `ridge`, so that the penguin rolls off it.
        spec.body("torso").add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[-.057 - d.ridge + .010, 0, 0, -.054 - d.ridge + .010, 0, .050],
                                    size=[.010, 0, 0], mass=.003, contype=1, conaffinity=1, rgba=[.55, .78, .95, 1])
    if face:    # eyes, beak and white front, for films only. They weigh nothing and touch nothing
        E, white, black = mujoco.mjtGeom.mjGEOM_ELLIPSOID, [1, 1, 1, 1], [.05, .05, .05, 1]
        paint = lambda body, pos, size, rgba: spec.body(body).add_geom(type=E, pos=pos, size=size, rgba=rgba, mass=0, contype=0, conaffinity=0)
        z0 = 0.062   # the head's own origin is this far above the hips
        paint("torso", [.0165, 0, .014], [.0445, .046, .032], white)
        paint("head", [.012, 0, .086 - z0], [.043, .040, .027], white)
        for y in (-.020, .020):
            paint("head", [.0475, y, .096 - z0], [.0065, .0065, .0075], black)
        paint("head", [.054, 0, .083 - z0], [.013, .012, .006], [1, .62, .2, 1])
    m = spec.compile()
    ranges = {"hip_roll": (-d.roll, d.roll), "hip_pitch": d.hip_pitch, "ankle": d.ankle, "flipper": d.flipper}
    for name in JOINTS:
        j, act, s = m.joint(name).id, m.actuator(name).id, d.leg if name in LEGS else d.flip
        for kind, limits in ranges.items():
            if name.endswith(kind):
                m.jnt_range[j] = np.radians(limits)
        dof = m.jnt_dofadr[j]
        m.dof_damping[dof], m.dof_armature[dof], m.dof_frictionloss[dof] = s.stall / s.speed, s.inertia, s.friction
        m.actuator_gainprm[act, 0], m.actuator_biasprm[act, 1] = s.stiffness, -s.stiffness
        # MuJoCo takes damping off the pushing torque, so at speed the limit is a little stricter than in the servo.
        m.actuator_forcerange[act] = -s.limit, s.limit
    for side in ("left", "right"):
        foot, sole = m.body(f"{side}_foot").id, m.geom(f"{side}_sole").id
        m.body_pos[foot, 2] -= d.leg_extra
        m.geom_size[sole, 0] -= d.toe_cut / 2
        m.geom_pos[sole, 0] -= d.toe_cut / 2
    m.geom_friction[:, 0] = d.grip
    mujoco.mj_setConst(m, mujoco.MjData(m))
    return m


def motor(volts=6.0, limit=0.5, stiffness=4.0):
    """The HD-1910 before gear losses, for the policy training, which adds load friction at every tick."""
    return Servo(0.85 * volts / 6, 0.85 * volts / 6 * limit, 9.8 * volts / 6, 1.7e-3, 0.015, stiffness)


LOAD_FRICTION = 0.35


def randomized(d: Design, n: int, seed=0, dt=0.004, base=None):
    """n penguins that differ in weight, balance, grip, motor strength, stiffness and gear inertia."""
    cfg = config.load("hd1910")
    r = cfg["randomize"]
    rng, base = np.random.default_rng(seed), base or build(d, dt)
    data, out = mujoco.MjData(base), []
    torso, head = base.body("torso").id, base.body("head").id
    for _ in range(n):
        m = copy.copy(base)
        m.geom_friction[:, 0] = rng.uniform(*r["floor_grip"])
        m.geom_friction[:, 1] = np.exp(rng.uniform(*np.log(r["floor_twist"])))
        for b in (torso, head):
            s = rng.uniform(*r["mass_scale"])
            m.body_mass[b] *= s
            m.body_inertia[b] *= s
            m.body_ipos[b] += rng.uniform(-1, 1, 3) * r["centre_of_mass_shift"]
        m.actuator_forcerange[:] *= rng.uniform(*r["torque_scale"])
        k = rng.uniform(*r["stiffness_scale"]) * rng.uniform(.9, 1.1, m.nu)
        m.actuator_gainprm[:, 0] *= k
        m.actuator_biasprm[:, 1] *= k
        m.dof_damping[6:] *= rng.uniform(*r["damping_scale"], m.nv - 6)
        m.dof_frictionloss[6:] *= rng.uniform(*r["friction_scale"], m.nv - 6)
        m.dof_armature[6:] *= rng.uniform(*r["gear_inertia_scale"]) * rng.uniform(.9, 1.1, m.nv - 6)
        mujoco.mj_setConst(m, data)
        out.append(m)
    return out
