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
        self.yaw_total, self._yaw = 0.0, 0.0
        self.torques, self.fell = [], False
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
            gravity = gravity + self.rng.normal(0, 0.01, 3)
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

    def tick(self, speed, turn):
        self.last_action = self.policy(self.observation(speed, turn))
        want = np.clip(self.policy.default_pose + self.policy.action_scale * self.last_action, -self.limits, self.limits)
        step = self.cfg["control"]["max_target_change"]
        self.target = self.target + np.clip(want - self.target, -step, step)
        if self.move_extras:
            if self.rng.random() < self.dt:
                self.goal = self.rng.uniform(-1, 1, 3) * self.extra_limits
            self.d.ctrl[self.extra] += np.clip(self.goal - self.d.ctrl[self.extra], -3 * self.dt, 3 * self.dt)
        for k in range(self.sub):
            if k == min(self.delay, self.sub - 1):
                self.d.ctrl[self.act] = np.round(self.target / self.count) * self.count
            mujoco.mj_step(self.m, self.d)
        self.torques.append(self.d.actuator_force[self.act].copy())
        w, x, y, z = self.d.qpos[3:7]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.yaw_total += (yaw - self._yaw + math.pi) % (2 * math.pi) - math.pi
        self._yaw = yaw
        self.fell |= bool(1 - 2 * (x * x + y * y) < 0.6 or self.d.qpos[2] < 0.55 * pm.hip_height(self.cfg))
        return not self.fell
