"""A dress rehearsal: runs policy.bin the way the firmware will, on one penguin in ordinary MuJoCo.

It shares no code with the training task on purpose. If training and this file disagree about an
input or a sign, the penguin falls over here instead of on your desk.
"""
import math

import mujoco
import numpy as np

from . import model as pm


class Rehearsal:
    def __init__(self, cfg, policy, model=None, physics_hz=500, delay=0.010, seed=0, move_extras=True, noise=True):
        self.cfg, self.policy, self.noise, self.move_extras = cfg, policy, noise, move_extras
        self.m = model if model is not None else pm.build_model(cfg)
        self.m.opt.timestep = 1 / physics_hz
        self.d, self.rng = mujoco.MjData(self.m), np.random.default_rng(seed)
        self.sub = round(physics_hz / cfg["control"]["policy_hz"])
        self.delay = round(delay * physics_hz)
        self.dt = 1 / cfg["control"]["policy_hz"]
        self.qadr = [self.m.joint(j).qposadr[0] for j in pm.LEG_JOINTS]
        self.vadr = [self.m.joint(j).dofadr[0] for j in pm.LEG_JOINTS]
        self.act = [self.m.actuator(j).id for j in pm.LEG_JOINTS]
        self.extra = [self.m.actuator(j).id for j in pm.EXTRA_JOINTS]
        self.limits, self.extra_limits = pm.leg_limits(cfg), pm.extra_limits(cfg)
        self.count = math.radians(cfg["servo"]["step"])
        pose = policy.default_pose.astype(float)
        lean = -(pose[1] + pose[2])
        self.d.qpos[3:7] = [math.cos(lean / 2), 0, math.sin(lean / 2), 0]
        self.d.qpos[self.qadr] = pose
        self.d.ctrl[self.act] = pose
        self.target, self.last_action = pose.copy(), np.zeros(6)
        self.last_angles, self.phase, self.goal = None, 0.0, np.zeros(3)
        self.yaw_total, self._yaw, self.drift = 0.0, 0.0, np.zeros(3)
        self.torques, self.lifts, self.fell = [], [], False
        servo = cfg["servo"]
        self.loss = servo["stall_torque"] / servo["no_load_speed"]
        self.lowest = 0.55 * pm.hip_height(cfg)  # hips below this means it has fallen
        self.base_friction = self.m.dof_frictionloss[self.vadr].copy()
        self.load_friction = servo["load_friction"] * (self.rng.uniform(*cfg["randomize"]["load_friction_scale"]) if model is not None else 1)
        mujoco.mj_forward(self.m, self.d)

    def observation(self, speed, turn):
        d, walk = self.d, float(speed != 0 or turn != 0)
        gyro = d.sensor("gyro").data.copy()
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, d.qpos[3:7])
        gravity = -rot.reshape(3, 3)[2]
        angles = np.round(d.qpos[self.qadr] / self.count) * self.count
        if self.noise:
            gyro += self.rng.normal(0, 0.03, 3)
            # The robot's tilt estimate wanders by a few degrees over about a second.
            size, keep = math.radians(self.cfg["randomize"]["tilt_drift"]), self.dt
            self.drift += -keep * self.drift + math.sqrt(2 * keep) * size * self.rng.normal(0, 1, 3)
            gravity = gravity + np.cross(self.drift, gravity) + self.rng.normal(0, 0.01, 3)
            gravity /= np.linalg.norm(gravity)
        speeds = np.zeros(6) if self.last_angles is None else (angles - self.last_angles) / self.dt
        self.last_angles = angles
        self.phase = self.phase if walk else 0.0
        clock = 2 * math.pi * self.phase
        obs = np.concatenate([gyro, gravity, [speed, turn, walk], angles - self.policy.default_pose, speeds,
                              self.last_action, [math.sin(clock), math.cos(clock)]])
        if walk:
            self.phase = (self.phase + self.policy.gait_hz * self.dt) % 1.0
        return obs

    def motor_push(self):
        """Torque from each leg motor, before friction. This is what the current, and so the heat, follows."""
        return self.d.actuator_force[self.act] - self.loss * self.d.qvel[self.vadr]

    def tick(self, speed, turn):
        self.last_action = self.policy(self.observation(speed, turn))
        want = np.clip(self.policy.default_pose + self.policy.action_scale * self.last_action, -self.limits, self.limits)
        # Keep the feet apart, and the feet clear of the body. See docs/policy-interface.md.
        lr, lp, la, rr, rp, ra = want
        crossing = max(0.0, rr - lr - math.radians(1))
        lr, rr = lr + crossing / 2, rr - crossing / 2
        tilt = math.radians(30)
        over_l = lp + la - min(max(lp + la, -tilt), tilt)
        over_r = rp + ra - min(max(rp + ra, -tilt), tilt)
        want = np.array([lr, lp, la - over_l, rr, rp, ra - over_r])
        step = self.cfg["control"]["max_target_change"]
        self.target = self.target + np.clip(want - self.target, -step, step)
        if self.move_extras:
            if self.rng.random() < self.dt:
                self.goal = self.rng.uniform(-1, 1, 3) * self.extra_limits
            step = self.cfg["joints"]["wave_speed"] * self.dt
            self.d.ctrl[self.extra] += np.clip(self.goal - self.d.ctrl[self.extra], -step, step)
        for k in range(self.sub):
            if k == min(self.delay, self.sub - 1):
                self.d.ctrl[self.act] = np.round(self.target / self.count) * self.count
            if self.load_friction:
                self.m.dof_frictionloss[self.vadr] = self.base_friction + self.load_friction * np.abs(self.motor_push())
            mujoco.mj_step(self.m, self.d)
        self.torques.append(self.motor_push())
        self.lifts.append(max(self.d.sensor(f"{side}_sole_pos").data[2] for side in ("left", "right")))
        w, x, y, z = self.d.qpos[3:7]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.yaw_total += (yaw - self._yaw + math.pi) % (2 * math.pi) - math.pi
        self._yaw = yaw
        self.fell |= bool(1 - 2 * (x * x + y * y) < 0.6 or self.d.qpos[2] < self.lowest)
        return not self.fell
