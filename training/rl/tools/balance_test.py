"""How much does it matter that the finished penguin's weight sits slightly off centre?

Run from training/rl: uv run python tools/balance_test.py policies/walk-hd1910.bin hd1910

Each simulated penguin gets a random balance error. "Corrected" means two things a builder can do:
- sideways: move the battery, or add a small weight, until both feet carry the same load, within 0.5 mm
- front to back: lean the body with a fixed ankle angle until the balance point is where the design has it, within 0.5 mm
"""
import sys
from multiprocessing import Pool

import mujoco
import numpy as np

from penguin_rl import config
from penguin_rl import model as pm
from penguin_rl.deploy import Rehearsal
from penguin_rl.policy_file import Policy

REQUESTS = [(0.08, 0), (-0.05, 0), (0, 0.5), (0, -0.5), (0.06, 0.3)]
HEIGHT = 0.085  # floor to balance point, metres
TRIALS = 400


def balance_point(m):
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return d.subtree_com[1].copy()


class Leaned(Rehearsal):
    """The body leans by a fixed angle, and the policy is told that this is upright."""

    def __init__(self, cfg, policy, model, lean, **kw):
        super().__init__(cfg, policy, model, **kw)
        self.lean, self.offset = lean, np.array([0, 0, -lean, 0, 0, -lean])
        pose = policy.default_pose + self.offset
        tilt = (lean - policy.default_pose[1] - policy.default_pose[2]) / 2
        self.d.qpos[3:7] = [np.cos(tilt), 0, np.sin(tilt), 0]
        self.d.qpos[self.qadr] = self.d.ctrl[self.act] = self.target = pose
        self.policy = Shifted(policy, self.offset)

    def observation(self, speed, turn):
        legs = self.d.qpos[self.qadr].copy()
        self.d.qpos[self.qadr] = legs - self.offset
        obs = super().observation(speed, turn)
        self.d.qpos[self.qadr] = legs
        for part in (slice(0, 3), slice(3, 6)):
            obs[part] = obs[part] + np.cross([0, self.lean, 0], obs[part])
        return obs


class Shifted:
    def __init__(self, policy, offset):
        self.policy, self.offset, self.default_pose = policy, offset, policy.default_pose + offset
        self.action_scale, self.gait_hz = policy.action_scale, policy.gait_hz

    def __call__(self, obs):
        obs = obs.copy()
        obs[9:15] += self.offset
        return self.policy(obs)


def falls(job):
    path, experiment, corrected, i = job
    cfg, policy = config.load(experiment), Policy.load(path)
    m = pm.random_models(cfg, 1, np.random.default_rng(50000 + i))[0]
    settings = dict(seed=i, delay=0.02 * (i % 20) / 19)
    if corrected:
        error = balance_point(m) - balance_point(pm.build_model(cfg))
        error[:2] += np.random.default_rng(i).uniform(-0.0005, 0.0005, 2)
        m.body_ipos[1, 1] -= error[1] * m.body_mass.sum() / m.body_mass[1]
        sim = Leaned(cfg, policy, m, -error[0] / HEIGHT, **settings)
    else:
        sim = Rehearsal(cfg, policy, m, **settings)
    return any(not sim.tick(*REQUESTS[i % 5]) for _ in range(600))


if __name__ == "__main__":
    path, experiment = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None
    with Pool() as pool:
        for corrected in (False, True):
            fell = sum(pool.map(falls, [(path, experiment, corrected, i) for i in range(TRIALS)], chunksize=5))
            print(f"{'corrected' if corrected else 'as built '}: {fell} of {TRIALS} fell within 12 seconds")
