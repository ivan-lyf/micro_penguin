"""The walking task: what the policy sees, what it controls, and what earns it points.

Thousands of penguins are simulated side by side, so every variable holds one row per penguin.
The layout of the 29 inputs is a contract with the firmware. See docs/policy-interface.md
before changing it.
"""
import math

import numpy as np
import torch

from . import model as pm

OBS_NAMES = (["gyro_x", "gyro_y", "gyro_z", "gravity_x", "gravity_y", "gravity_z", "want_speed", "want_turn", "walk_flag"]
             + [f"{j}_angle" for j in pm.LEG_JOINTS] + [f"{j}_speed" for j in pm.LEG_JOINTS]
             + [f"{j}_last_action" for j in pm.LEG_JOINTS] + ["clock_sin", "clock_cos"])
OBS_DIM, ACT_DIM = len(OBS_NAMES), len(pm.LEG_JOINTS)
# Fixed numbers that bring every input to a size of roughly 1, which networks learn from best.
OBS_STD = [4.0] * 3 + [0.3, 0.3, 1.0] + [0.1, 0.8, 1.0] + [0.4] * 6 + [5.0] * 6 + [1.0] * 6 + [1.0] * 2

# How to swap left and right. A mirrored penguin should do the mirrored thing, so every
# experience can be learned from twice. Roll, yaw and sideways values also change sign.
_LEG_SWAP, _LEG_SIGN = [3, 4, 5, 0, 1, 2], [-1, 1, 1, -1, 1, 1]
OBS_SWAP = list(range(9)) + [9 + i for i in _LEG_SWAP] + [15 + i for i in _LEG_SWAP] + [21 + i for i in _LEG_SWAP] + [27, 28]
OBS_SIGN = [-1, 1, -1, 1, -1, 1, 1, -1, 1] + _LEG_SIGN * 3 + [-1, 1]

FEET_MARGIN, FOOT_TILT = math.radians(1), math.radians(30)


def mirror_obs(obs):
    out = obs[..., OBS_SWAP] * torch.tensor(OBS_SIGN, dtype=obs.dtype, device=obs.device)
    # Left and right feet take turns half a cycle apart, which flips sin and cos. Standing has no turns.
    out[..., 28] = torch.where(obs[..., 8] > 0, -obs[..., 28], obs[..., 28])
    return out


def mirror_act(act):
    return act[..., _LEG_SWAP] * torch.tensor(_LEG_SIGN, dtype=act.dtype, device=act.device)


def rotate_inverse(q, v):
    """Express a world direction v in the body's own frame. q is (w, x, y, z)."""
    w, xyz = q[:, :1], q[:, 1:]
    t = 2 * torch.cross(xyz, v, dim=1)
    return v - w * t + torch.cross(xyz, t, dim=1)


def close(error, tolerance):
    """1 when spot on, about a third when off by the tolerance. Every bit closer pays a bit more."""
    return torch.exp(-error.abs() / tolerance)


def keep_clear(target):
    """Two rules that stop the penguin hitting itself. Same order and signs as the firmware.

    The feet are 2 mm apart: right hip roll minus left hip roll may be at most 1 degree.
    The foot must miss the body's lower edge: hip pitch plus ankle stays within 30 degrees.
    Crossing feet are corrected half on each side, which keeps the lean both legs share.
    Foot tilt is corrected at the ankle only, which keeps the stride.
    """
    t = target.clone()
    push = (t[:, 3] - t[:, 0] - FEET_MARGIN).clamp(min=0) / 2
    t[:, 0] += push
    t[:, 3] -= push
    for hip, ankle in ((1, 2), (4, 5)):
        total = t[:, hip] + t[:, ankle]
        t[:, ankle] -= total - total.clamp(-FOOT_TILT, FOOT_TILT)
    return t


class PenguinEnv:
    def __init__(self, cfg, engine, seed: int = 0, noise: bool = True, commands=None, pushes: bool = True):
        self.cfg, self.engine, self.noise, self.fixed_commands, self.pushes = cfg, engine, noise, commands, pushes
        self.n, self.dev = engine.n, torch.device(engine.device)
        self.rng = torch.Generator(device=self.dev).manual_seed(seed)
        c = cfg["control"]
        self.dt = 1 / c["policy_hz"]
        self.substeps = round(c["physics_hz"] / c["policy_hz"])
        T = lambda x: torch.as_tensor(np.asarray(x), dtype=torch.float32, device=self.dev)
        self.scale = T(np.radians(c["action_scale"] * 2))
        self.default = T(np.radians(c["default_pose"] * 2))
        self.limits, self.extra_limits = T(pm.leg_limits(cfg)), T(pm.extra_limits(cfg))
        self.count = math.radians(cfg["servo"]["step"])
        self.motor_loss = cfg["servo"]["stall_torque"] / cfg["servo"]["no_load_speed"]
        # Gears rub harder the more push goes through them. Each penguin's gears are a little different.
        self.base_friction = engine.leg_friction_now().to(self.dev)
        self.load_friction = cfg["servo"]["load_friction"] * self.uniform((self.n, 6), *cfg["randomize"]["load_friction_scale"])
        self.stand_height = pm.hip_height(cfg)
        self.weights = cfg["rewards"]
        n, z = self.n, lambda *s: torch.zeros(*s, device=self.dev)
        self.action, self.last_action, self.target, self.last_target = z(n, 6), z(n, 6), z(n, 6), z(n, 6)
        self.command, self.walk, self.phase = z(n, 2), z(n), z(n)
        self.average = z(n, 3)          # forward speed, sideways speed and turn rate, smoothed over a waddle
        self.reported, self.joint_speed, self.effort, self.heat = z(n, 6), z(n, 6), z(n, 6), z(n, 6)
        self.wave_step = cfg["joints"]["wave_speed"] * self.dt
        self.age, self.extra_goal, self.extra_now = z(n), z(n, 3), z(n, 3)
        self.delay = torch.zeros(n, dtype=torch.long, device=self.dev)
        self.gyro_bias, self.zero_error, self.imu_tilt, self.tilt_drift = z(n, 3), z(n, 6), z(n, 3), z(n, 3)
        self.episode_steps = round(20 / self.dt)
        self.totals = {}
        self.strictness = 1.0  # training raises this from 0.2 to 1
        self.heat_strictness = 1.0  # and this from 0.05 to 1, later
        self.reset(torch.ones(n, dtype=torch.bool, device=self.dev))
        self.age = self.uniform((n,), 0, self.episode_steps).floor()  # so that they don't all restart together
        self.engine.step(self.motor_targets())
        self.read_sensors()

    # ---- random numbers -------------------------------------------------------------------
    def uniform(self, shape, low=-1.0, high=1.0):
        return low + (high - low) * torch.rand(shape, generator=self.rng, device=self.dev)

    # ---- starting over --------------------------------------------------------------------
    def reset(self, mask):
        """Put the masked penguins back on their feet, slightly wobbly, with new sensor errors."""
        k = int(mask.sum())
        if k == 0:
            return
        r, e = self.cfg["randomize"], self.engine
        q, v = torch.zeros(k, e.qpos.shape[1], device=self.dev), self.uniform((k, e.qvel.shape[1])) * 0.05
        lean = -(self.default[1] + self.default[2])  # keeps the soles flat in the default pose
        tilt = self.uniform((k, 2)) * 0.05
        tilt[:, 1] += lean
        half = self.uniform((k,), -math.pi, math.pi) / 2
        cz, sz = torch.cos(half), torch.sin(half)
        cx, sx, cy, sy = torch.cos(tilt[:, 0] / 2), torch.sin(tilt[:, 0] / 2), torch.cos(tilt[:, 1] / 2), torch.sin(tilt[:, 1] / 2)
        q[:, 3] = cx * cy * cz + sx * sy * sz
        q[:, 4] = sx * cy * cz - cx * sy * sz
        q[:, 5] = cx * sy * cz + sx * cy * sz
        q[:, 6] = cx * cy * sz - sx * sy * cz
        q[:, 2] = self.stand_height + 0.002
        legs = self.default + self.uniform((k, 6)) * 0.05
        # Joint order inside the simulator follows the body tree: torso, head, flippers, legs.
        q[:, 10:16] = legs
        e.qpos[mask], e.qvel[mask] = q, v
        for x in (self.action, self.last_action, self.joint_speed, self.effort, self.heat, self.average, self.extra_goal, self.extra_now):
            x[mask] = 0
        self.age[mask] = 0
        self.phase[mask] = 0
        self.target[mask], self.last_target[mask] = legs, legs
        self.delay[mask] = self.uniform((k,), 0, r["command_delay"] / self.dt * self.substeps + 1).long().clamp(max=self.substeps)
        on = 1.0 if self.noise else 0.0
        self.gyro_bias[mask] = self.uniform((k, 3)) * r["gyro_bias"] * on
        self.zero_error[mask] = self.uniform((k, 6)) * math.radians(r["joint_zero_error"]) * on
        self.imu_tilt[mask] = self.uniform((k, 3)) * math.radians(r["imu_tilt_error"]) * on
        self.tilt_drift[mask] = 0
        self.reported[mask] = legs + self.zero_error[mask]
        self.new_commands(mask)

    def new_commands(self, mask):
        k, c = int(mask.sum()), self.cfg["commands"]
        if k == 0:
            return
        if self.fixed_commands is not None:
            cmd = self.fixed_commands.to(self.dev)[mask]
        else:
            kind = self.uniform((k,), 0, 1)
            cmd = torch.stack([self.uniform((k,), *c["speed"]), self.uniform((k,), *c["turn"])], 1)
            cmd[kind < c["stand_fraction"]] = 0
            cmd[(kind >= c["stand_fraction"]) & (kind < c["stand_fraction"] + c["turn_only_fraction"]), 0] = 0
        self.command[mask] = cmd
        self.walk[mask] = (cmd.abs().sum(1) > 1e-6).float()
        self.phase[mask] *= self.walk[mask]  # the clock is held at 0 while standing

    # ---- one tick of 20 ms ----------------------------------------------------------------
    def motor_targets(self):
        """Targets for each physics step. The new one only arrives after this penguin's delay."""
        step = torch.arange(self.substeps, device=self.dev)[None, :, None]
        legs = torch.where(step < self.delay[:, None, None], self.last_target[:, None], self.target[:, None])
        extra = self.extra_now[:, None].expand(-1, self.substeps, -1)
        # The servo only understands whole position counts.
        return torch.cat([torch.round(legs / self.count) * self.count, extra], 2)

    def step(self, raw_action):
        cfg, e = self.cfg, self.engine
        self.last_action, self.action = self.action, raw_action.clamp(-1, 1)
        want = keep_clear((self.default + self.scale * self.action).clamp(-self.limits, self.limits))
        change = cfg["control"]["max_target_change"]
        self.last_target = self.target
        self.target = self.last_target + (want - self.last_target).clamp(-change, change)

        # Head and flippers wander towards random goals at up to 3 rad/s.
        pick = self.uniform((self.n,), 0, 1) < self.dt
        self.extra_goal[pick] = self.uniform((int(pick.sum()), 3)) * self.extra_limits
        self.extra_now += (self.extra_goal - self.extra_now).clamp(-self.wave_step, self.wave_step)

        if self.pushes:
            shove = self.uniform((self.n,), 0, 1) < self.dt / cfg["randomize"]["push_every"]
            e.qvel[shove, :2] += self.uniform((int(shove.sum()), 2)) * cfg["randomize"]["push_speed"]

        if self.noise:
            # Footsteps shake the accelerometer, so the estimated tilt wanders by a few degrees over about a second.
            size, keep = math.radians(cfg["randomize"]["tilt_drift"]), self.dt / 1.0
            self.tilt_drift += -keep * self.tilt_drift + math.sqrt(2 * keep) * size * torch.randn(self.n, 3, generator=self.rng, device=self.dev)

        if cfg["servo"]["load_friction"]:
            e.set_leg_friction(self.base_friction + self.load_friction * self.push_now.abs())
        e.step(self.motor_targets())
        self.phase = torch.where(self.walk > 0, (self.phase + cfg["control"]["gait_hz"] * self.dt) % 1.0, 0.0)
        self.age += 1
        self.read_sensors()

        broken = ~torch.isfinite(e.qpos).all(1) | ~torch.isfinite(e.qvel).all(1)
        fell = broken | (self.gravity_true[:, 2] > -0.6) | (e.qpos[:, 2] < 0.55 * self.stand_height)
        reward = torch.nan_to_num(self.reward(fell))
        timeout = (self.age >= self.episode_steps) & ~fell
        done = fell | timeout
        final_critic = self.critic_obs() if timeout.any() else None
        self.reset(done)
        renew = (self.uniform((self.n,), 0, 1) < self.dt / cfg["commands"]["seconds_per_command"]) & ~done
        if self.fixed_commands is None:
            self.new_commands(renew)
        if done.any():
            self.refresh_after_reset(done)
        return reward, done, {"timeout": timeout, "fell": fell, "final_critic": final_critic}

    def read_sensors(self):
        e, s = self.engine, self.engine.sensors
        q, v = torch.nan_to_num(e.qpos), torch.nan_to_num(e.qvel)
        self.gyro = torch.nan_to_num(s[:, 0:3])
        self.contact = (s[:, 3:5] > 0).float()
        self.sole_height = torch.stack([s[:, 7], s[:, 13]], 1)
        self.sole_speed = torch.stack([s[:, 8:10].norm(dim=1), s[:, 14:16].norm(dim=1)], 1)
        # Motor current follows drive minus the loss from spinning, so this is what heats the servo.
        # Heat grows with the square, so pushing back and forth counts as much as pushing one way.
        # "effort" is the steady push that is left when back and forth cancel out.
        effort = torch.nan_to_num(s[:, 17:23]) - self.motor_loss * v[:, 9:15].clamp(-30, 30)
        self.push_now = effort
        self.effort += (effort - self.effort) * (self.dt / 0.2)
        self.heat += ((effort / self.cfg["servo"]["rated_torque"]) ** 2 - self.heat) * (self.dt / 0.2)
        down = torch.tensor([0.0, 0.0, -1.0], device=self.dev).expand(self.n, 3)
        self.gravity_true = rotate_inverse(q[:, 3:7], down)
        # Speed in the direction the penguin is facing, ignoring tilt.
        w, x, y, z = q[:, 3:7].unbind(1)
        yaw = torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        cos, sin = torch.cos(yaw), torch.sin(yaw)
        now = torch.stack([cos * v[:, 0] + sin * v[:, 1], -sin * v[:, 0] + cos * v[:, 1],
                           -(self.gyro * self.gravity_true).sum(1)], 1)
        self.average += (now - self.average) * (self.dt * self.cfg["control"]["gait_hz"])
        self.joints = q[:, 10:16]
        reported = torch.round((self.joints + self.zero_error) / self.count) * self.count
        if self.noise:
            reported = reported + torch.round(self.uniform((self.n, 6)) * math.radians(self.cfg["randomize"]["joint_noise"]) / self.count) * self.count
        self.joint_speed = (reported - self.reported) / self.dt
        self.reported = reported

    def refresh_after_reset(self, mask):
        """Sensor values for penguins that were just put back on their feet."""
        q = self.engine.qpos[mask, 3:7]
        down = torch.tensor([0.0, 0.0, -1.0], device=self.dev).expand(len(q), 3)
        self.gravity_true[mask] = rotate_inverse(q, down)
        self.gyro[mask] = 0
        self.contact[mask] = 1
        self.joints = self.engine.qpos[:, 10:16]
        self.joint_speed[mask] = 0

    # ---- what the policy sees -------------------------------------------------------------
    def obs(self):
        """The 29 numbers the real robot can measure, with realistic errors."""
        r = self.cfg["randomize"]
        gyro, gravity = self.gyro, self.gravity_true
        if self.noise:
            gyro = gyro + self.gyro_bias + torch.cross(self.imu_tilt, gyro, dim=1) + self.uniform((self.n, 3)) * r["gyro_noise"]
            gravity = gravity + torch.cross(self.imu_tilt + self.tilt_drift, gravity, dim=1) + self.uniform((self.n, 3)) * r["gravity_noise"]
            gravity = gravity / gravity.norm(dim=1, keepdim=True)
        a = 2 * math.pi * self.phase
        return torch.cat([gyro, gravity, self.command, self.walk[:, None], self.reported - self.default, self.joint_speed,
                          self.action, torch.sin(a)[:, None], torch.cos(a)[:, None]], 1)

    def critic_obs(self):
        """Extra true values that only exist in simulation. They help judge the policy during training."""
        a = 2 * math.pi * self.phase
        return torch.cat([self.gyro / 4, self.gravity_true / 0.3, self.command / 0.2, self.walk[:, None], (self.joints - self.default) / 0.4,
                          torch.nan_to_num(self.engine.qvel[:, 9:15]).clamp(-30, 30) / 5, self.action, self.last_action,
                          torch.sin(a)[:, None], torch.cos(a)[:, None], self.average / 0.1, self.contact,
                          torch.nan_to_num(self.engine.qpos[:, 2:3] - self.stand_height).clamp(-.1, .1) / 0.01,
                          torch.nan_to_num(self.engine.qvel[:, :3]).clamp(-3, 3) / 0.2, self.extra_now], 1)

    # ---- what earns points ----------------------------------------------------------------
    def reward(self, fell):
        walk, stand = self.walk, 1 - self.walk
        s = torch.sin(2 * math.pi * self.phase)
        # First half of the clock: left foot should be in the air. Second half: right foot.
        lift = torch.stack([s, -s], 1).clamp(min=0) * walk[:, None]
        should_be_down = torch.where(lift > 0.35, -1.0, torch.where(lift > 0, 0.0, 1.0))
        servo = self.cfg["servo"]
        load = (self.effort / servo["rated_torque"]) ** 2
        terms = {
            "track_speed": close(self.average[:, 0] - self.command[:, 0], 0.03),
            "track_turn": close(self.average[:, 2] - self.command[:, 1], 0.2),
            "waddle_hint": walk * torch.exp(-(self.joints[:, [0, 3]] - 0.2 * s[:, None]).square().sum(1) / 0.15**2),
            "stepping": (should_be_down * (2 * self.contact - 1)).sum(1) / 2,
            "foot_lift": (lift * (self.sole_height / 0.008).clamp(0, 1)).sum(1),
            "alive": torch.ones(self.n, device=self.dev),
            "sideways": (self.average[:, 1] / 0.05) ** 2,
            "tilt": self.gravity_true[:, :2].square().sum(1),
            "body_wobble": self.gyro[:, :2].square().sum(1),
            "action_change": (self.action - self.last_action).square().sum(1),
            "steady_push": load.sum(1),
            "servo_heat": self.heat.sum(1),
            "joint_speed": torch.nan_to_num(self.engine.qvel[:, 9:15]).clamp(-30, 30).square().sum(1),
            "foot_slip": (self.contact * self.sole_speed.clamp(max=1) / 0.1).sum(1) * walk,
            "restless_standing": stand * (self.action - self.last_action).abs().sum(1),
            "stand_still": stand * ((self.joints - self.default).abs().sum(1) + (self.target - self.default).abs().sum(1) + self.joint_speed.abs().mean(1) * 0.2),
        }
        total = torch.zeros(self.n, device=self.dev)
        for name, value in terms.items():
            weight = self.weights[name] * (self.strictness if self.weights[name] < 0 else 1)
            if name == "servo_heat":
                weight *= self.heat_strictness
            points = weight * value.clamp(max=50) * self.dt
            self.totals[name] = points.mean()
            total += points
        self.totals["fall"] = self.weights["fall"] * fell.float().mean()
        return total + self.weights["fall"] * fell.float()
