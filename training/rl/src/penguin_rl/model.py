"""Builds the simulated penguin from penguin.toml.

Axes: x points forward, y to the penguin's left, z up.
Legs are in the same order everywhere (simulation, policy, firmware): see LEG_JOINTS.
"""
import copy

import mujoco
import numpy as np

from . import body_file
from .config import ROOT

LEG_JOINTS = ["left_hip_roll", "left_hip_pitch", "left_ankle", "right_hip_roll", "right_hip_pitch", "right_ankle"]
LEG_DOFS = slice(9, 15)  # where the legs sit among the speeds: 6 for the body, 3 for head and flippers, then legs
EXTRA_JOINTS = ["head_yaw", "left_flipper", "right_flipper"]


def leg_limits(cfg) -> np.ndarray:
    j = cfg["joints"]
    return np.radians([j["hip_roll_limit"], j["hip_pitch_limit"], j["ankle_limit"]] * 2)


def extra_limits(cfg) -> np.ndarray:
    j = cfg["joints"]
    return np.radians([j["head_yaw_limit"], j["flipper_limit"], j["flipper_limit"]])


def design_file(cfg):
    """The parts exported from the 3D design, or None to use the simple shapes and the numbers in [body]."""
    name = cfg["body"].get("file")
    return body_file.load(ROOT / name) if name else None


def hip_height(cfg) -> float:
    if cfg["body"].get("file"):
        return body_file.hip_height(design_file(cfg))
    return cfg["body"]["leg_length"] + cfg["body"]["ankle_height"]


def build_xml(cfg) -> str:
    pieces = design_file(cfg)
    if pieces:
        meshes, body = body_file.body_xml(pieces, cfg["body"].get("full_contact", False), cfg["body"].get("flat_facets", False))
        return wrap(cfg, meshes, body, body_file.hip_height(pieces))
    return wrap(cfg, "", simple_body(cfg), hip_height(cfg))


def simple_body(cfg) -> str:
    """Simple shapes with the sizes and weights from [body], for when there is no exported design."""
    b, j = cfg["body"], cfg["joints"]
    legs_mass = 2 * (b["hip_mass"] + b["shank_mass"] + b["foot_mass"])
    torso_mass = b["total_mass"] - legs_mass - b["head_mass"] - 2 * b["flipper_mass"]
    if torso_mass <= 0:
        raise ValueError("The parts in [body] already weigh more than total_mass")
    leg, rx, ry, rz = b["leg_length"], *b["torso_radii"]
    bx, by, bz = b["torso_mass_size"]
    half_h = 0.010
    blue, red, white = "0.55 0.78 0.95 1", "0.88 0.22 0.20 1", "1 1 1 1"

    legs = ""
    for side, y in (("left", b["hip_spacing"] / 2), ("right", -b["hip_spacing"] / 2)):
        legs += f"""
      <body name="{side}_hip" pos="0 {y} 0">
        <joint name="{side}_hip_roll" class="servo" axis="1 0 0" range="{-j['hip_roll_limit']} {j['hip_roll_limit']}"/>
        <geom type="box" size=".012 .008 .008" mass="{b['hip_mass']}" rgba="{blue}"/>
        <body name="{side}_shank">
          <joint name="{side}_hip_pitch" class="servo" axis="0 1 0" range="{-j['hip_pitch_limit']} {j['hip_pitch_limit']}"/>
          <geom type="capsule" fromto="0 0 0 0 0 {-leg}" size=".008" mass="{b['shank_mass']}" rgba="{red}"/>
          <body name="{side}_foot" pos="0 0 {-leg}">
            <joint name="{side}_ankle" class="servo" axis="0 1 0" range="{-j['ankle_limit']} {j['ankle_limit']}"/>
            <geom name="{side}_sole" type="ellipsoid" pos="{b['foot_forward']} 0 {half_h - b['ankle_height']}"
                  size="{b['foot_length'] / 2} {b['foot_width'] / 2} {half_h}" mass="{b['foot_mass']}"
                  contype="1" conaffinity="1" condim="4" solref=".008 1" rgba="{red}"/>
            <site name="{side}_sole" pos="{b['foot_forward']} 0 {-b['ankle_height']}" size=".002"/>
          </body>
        </body>
      </body>"""
    flippers = ""
    for side, sign in (("left", 1), ("right", -1)):
        flippers += f"""
      <body name="{side}_flipper" pos="0 {sign * ry * 0.95} {b['torso_height'] + rz * 0.3}">
        <joint name="{side}_flipper" class="servo" axis="0 1 0" range="{-j['flipper_limit']} {j['flipper_limit']}"/>
        <geom type="ellipsoid" pos="0 {sign * .006} {-b['flipper_length'] / 2}" size=".012 .004 {b['flipper_length'] / 2}" mass="{b['flipper_mass']}" rgba="{blue}"/>
      </body>"""

    hr, hz = b["head_radius"], b["head_height"]
    return f"""      <geom name="torso_weight" type="box" pos="0 0 {b['torso_mass_height']}" size="{bx / 2} {by / 2} {bz / 2}" mass="{torso_mass}" rgba="0 0 0 0"/>
      <geom name="torso" type="ellipsoid" pos="0 0 {b['torso_height']}" size="{rx} {ry} {rz}" mass="0" rgba="{blue}"/>
      <geom type="ellipsoid" pos=".006 0 {b['torso_height']}" size="{rx * .95} {ry * .75} {rz * .85}" mass="0" rgba="{white}"/>
      <body name="head" pos="0 0 {hz - hr * .6}">
        <joint name="head_yaw" class="servo" axis="0 0 1" range="{-j['head_yaw_limit']} {j['head_yaw_limit']}"/>
        <geom name="head" type="ellipsoid" pos="0 0 {hr * .6}" size="{hr} {hr * 1.08} {hr * .95}" mass="{b['head_mass']}" rgba="{blue}"/>
        <geom type="ellipsoid" pos="{hr * .14} 0 {hr * .55}" size="{hr * .9} {hr * .75} {hr * .7}" mass="0" rgba="{white}"/>
        <geom type="ellipsoid" pos="{hr * 1.05} 0 {hr * .4}" size=".014 .013 .007" mass="0" rgba="1 .62 .2 1"/>
        <geom type="sphere" pos="{hr * .95} {hr * .33} {hr * .75}" size=".007" mass="0" rgba=".05 .05 .05 1"/>
        <geom type="sphere" pos="{hr * .95} {-hr * .33} {hr * .75}" size=".007" mass="0" rgba=".05 .05 .05 1"/>
      </body>{flippers}{legs}"""


def wrap(cfg, meshes: str, body: str, height: float) -> str:
    """Everything around the body: floor, servos, sensors and physics settings."""
    s = cfg["servo"]
    actuators = "\n".join(
        f'    <position name="{n}" joint="{n}" kp="{s["stiffness"]}" forcerange="{-s["torque_limit"]} {s["torque_limit"]}"/>'
        for n in LEG_JOINTS + EXTRA_JOINTS)
    contacts = "\n".join(f'    <contact name="{x}_contact" geom1="{x}_sole" geom2="floor" data="found"/>' for x in ("left", "right"))
    sole = "\n".join(
        f'    <framepos name="{x}_sole_pos" objtype="site" objname="{x}_sole"/>\n'
        f'    <framelinvel name="{x}_sole_vel" objtype="site" objname="{x}_sole"/>' for x in ("left", "right"))
    torque = "\n".join(f'    <actuatorfrc name="{n}_torque" actuator="{n}"/>' for n in LEG_JOINTS)
    # A servo pushes less the faster it turns. Damping of stall / no-load speed reproduces that line.
    damping = s["stall_torque"] / s["no_load_speed"]
    return f"""<mujoco model="micro_penguin">
  <option timestep="{1 / cfg['control']['physics_hz']}" integrator="implicitfast" iterations="10" ls_iterations="20"/>
  <default>
    <geom contype="0" conaffinity="0" friction=".8 .005 .0001"/>
    <default class="servo"><joint damping="{damping}" armature="{s['gear_inertia']}" frictionloss="{s['friction']}"/></default>
  </default>
  <visual><global offwidth="960" offheight="720"/><headlight ambient=".45 .45 .45" diffuse=".5 .5 .5"/></visual>
  <asset>
{meshes}
    <texture name="grid" type="2d" builtin="checker" rgb1=".93 .94 .95" rgb2=".84 .86 .88" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="10 10" texuniform="true"/>
  </asset>
  <worldbody>
    <light pos="0 -1 2" dir="0 .4 -1"/>
    <geom name="floor" type="plane" size="0 0 .1" material="grid" contype="1" conaffinity="1"/>
    <body name="torso" pos="0 0 {height}">
      <freejoint name="root"/>
      <site name="imu"/>
{body}
    </body>
  </worldbody>
  <actuator>
{actuators}
  </actuator>
  <sensor>
    <gyro name="gyro" site="imu"/>
{contacts}
{sole}
{torque}
  </sensor>
</mujoco>"""


def build_model(cfg) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(build_xml(cfg))


# Every field that domain randomization is allowed to change.
RANDOM_FIELDS = ["body_mass", "body_inertia", "body_ipos", "body_subtreemass", "body_invweight0", "dof_invweight0",
                 "geom_friction", "dof_damping", "dof_frictionloss", "actuator_gainprm", "actuator_biasprm",
                 "actuator_forcerange", "dof_M0", "actuator_acc0", "dof_armature"]


def random_models(cfg, n: int, rng: np.random.Generator) -> list[mujoco.MjModel]:
    """n penguins, each with its own weight, balance, grip and servo strength (domain randomization)."""
    base, r = build_model(cfg), cfg["randomize"]
    data = mujoco.MjData(base)
    torso, head = base.body("torso").id, base.body("head").id
    models = []
    for _ in range(n):
        m = copy.copy(base)
        m.geom_friction[:, 0] = rng.uniform(*r["floor_grip"])
        m.geom_friction[:, 1] = np.exp(rng.uniform(*np.log(r["floor_twist"])))
        for body in (torso, head):
            scale = rng.uniform(*r["mass_scale"])
            m.body_mass[body] *= scale
            m.body_inertia[body] *= scale
            m.body_ipos[body] += rng.uniform(-1, 1, 3) * r["centre_of_mass_shift"]
        # One battery feeds all servos, so strength changes together; stiffness and wear differ per servo.
        strength = rng.uniform(*r["torque_scale"])
        m.actuator_forcerange[:] *= strength
        stiff = rng.uniform(*r["stiffness_scale"]) * rng.uniform(0.9, 1.1, m.nu)
        m.actuator_gainprm[:, 0] *= stiff
        m.actuator_biasprm[:, 1] *= stiff
        m.dof_damping[6:] *= rng.uniform(*r["damping_scale"], m.nv - 6)
        m.dof_frictionloss[6:] *= rng.uniform(*r["friction_scale"], m.nv - 6)
        m.dof_armature[6:] *= rng.uniform(*r["gear_inertia_scale"]) * rng.uniform(0.9, 1.1, m.nv - 6)
        mujoco.mj_setConst(m, data)
        models.append(m)
    return models
