"""Two ways to run the physics. The task, rewards and learning never know which one is in use.

CpuEngine    ordinary MuJoCo on every processor core. Works on a Mac.
WarpEngine   MuJoCo Warp on an NVIDIA graphics card (also runs, slowly, on a processor for testing).
"""
import os

import mujoco
import numpy as np
import torch
from mujoco import rollout

from .model import LEG_DOFS, RANDOM_FIELDS


class CpuEngine:
    device = "cpu"

    def __init__(self, models, threads: int | None = None):
        m = models[0]
        self.models, self.n, self.nq, self.nv = models, len(models), m.nq, m.nv
        self.leg_friction = [x.dof_frictionloss[LEG_DOFS] for x in models]  # live views into each model
        self.threads = threads or os.cpu_count()
        self.pool = rollout.Rollout(nthread=self.threads)
        self.data = [mujoco.MjData(m) for _ in range(self.threads)]
        self.state = np.zeros((self.n, mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS)))
        self.qpos = torch.zeros(self.n, m.nq)
        self.qvel = torch.zeros(self.n, m.nv)
        self.sensors = torch.zeros(self.n, m.nsensordata)

    def step(self, ctrl: torch.Tensor):
        """ctrl is (robots, physics steps, motors)."""
        nq, nv = self.nq, self.nv
        self.state[:, 1:1 + nq] = self.qpos.numpy()
        self.state[:, 1 + nq:1 + nq + nv] = self.qvel.numpy()
        states, sensors = self.pool.rollout(self.models, self.data, self.state, ctrl.double().numpy())
        last = states[:, -1]
        self.qpos.copy_(torch.from_numpy(last[:, 1:1 + nq]))
        self.qvel.copy_(torch.from_numpy(last[:, 1 + nq:1 + nq + nv]))
        self.sensors.copy_(torch.from_numpy(sensors[:, -1]))

    def leg_friction_now(self):
        return torch.tensor(np.array(self.leg_friction), dtype=torch.float32)

    def set_leg_friction(self, friction: torch.Tensor):
        for view, row in zip(self.leg_friction, friction.double().numpy()):
            view[:] = row

    def close(self):
        self.pool.close()


class WarpEngine:
    def __init__(self, models, device: str = "cuda:0"):
        import mujoco_warp as mjw
        import warp as wp
        self.mjw, self.wp, self.device, self.n = mjw, wp, device, len(models)
        base = models[0]
        with wp.ScopedDevice(device):
            self.m = mjw.put_model(base)
            for name in RANDOM_FIELDS:  # give every robot its own copy of the randomized values
                old = getattr(self.m, name, None)
                if old is None:
                    continue
                stacked = np.stack([getattr(x, name) for x in models]).astype(np.float32)
                setattr(self.m, name, wp.array(stacked, dtype=old.dtype))
            self.d = mjw.make_data(base, nworld=self.n, nconmax=8, njmax=48)
            m, d = self.m, self.d

            # Record the physics steps once as a graph, which the card can replay quickly.
            def one_step():
                mjw.step(m, d)
            self.graph = None
            if wp.get_device(device).is_cuda:
                with wp.ScopedCapture() as capture:
                    one_step()
                self.graph = capture.graph
            self.one_step = one_step
        self.qpos, self.qvel = wp.to_torch(self.d.qpos), wp.to_torch(self.d.qvel)
        self.sensors, self.ctrl = wp.to_torch(self.d.sensordata), wp.to_torch(self.d.ctrl)
        self.warmstart = wp.to_torch(self.d.qacc_warmstart)

    def step(self, ctrl: torch.Tensor):
        with self.wp.ScopedDevice(self.device):
            # The CPU engine starts each call without a guess for the solver, so do the same here.
            self.warmstart.zero_()
            for k in range(ctrl.shape[1]):
                self.ctrl.copy_(ctrl[:, k])
                if self.graph is None:
                    self.one_step()
                else:
                    self.wp.capture_launch(self.graph)

    def leg_friction_now(self):
        return self.wp.to_torch(self.m.dof_frictionloss)[:, LEG_DOFS].clone()

    def set_leg_friction(self, friction: torch.Tensor):
        self.wp.to_torch(self.m.dof_frictionloss)[:, LEG_DOFS] = friction

    def close(self):
        pass


def make_engine(models, device: str):
    return CpuEngine(models) if device == "cpu" else WarpEngine(models, device)
