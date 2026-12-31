"""Writes and reads policy.bin, the file the firmware loads. The layout is in docs/policy-interface.md."""
import struct
import zlib

import numpy as np

ACTIVATIONS = {"tanh": 0, "elu": 1, "relu": 2}


def run_layers(layers, activation, x):
    for i, (w, b) in enumerate(layers):
        x = w @ x + b
        if i < len(layers) - 1:
            if activation == 0:
                x = np.tanh(x)
            elif activation == 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
            else:
                x = np.maximum(x, 0)
    return x


class Policy:
    """What the firmware does, in numpy."""

    def __init__(self, layers, mean, std, action_scale, default_pose, gait_hz, activation=1):
        f = lambda v: np.asarray(v, np.float32)
        self.layers = [(f(w), f(b)) for w, b in layers]
        self.mean, self.std, self.action_scale, self.default_pose = f(mean), f(std), f(action_scale), f(default_pose)
        self.gait_hz, self.activation = float(gait_hz), activation

    def __call__(self, obs):
        x = np.clip((np.asarray(obs, np.float32) - self.mean) / self.std, -5, 5)
        return np.clip(run_layers(self.layers, self.activation, x), -1, 1).astype(np.float32)

    @property
    def parameters(self):
        return sum(w.size + b.size for w, b in self.layers)

    def save(self, path, test_obs):
        out = b"PGPL" + struct.pack("<6H", 1, len(self.mean), len(self.action_scale), len(self.layers), self.activation, 0)
        out += struct.pack("<f", self.gait_hz)
        for v in (self.action_scale, self.default_pose, self.mean, self.std):
            out += v.astype("<f4").tobytes()
        for w, b in self.layers:
            out += struct.pack("<2H", w.shape[1], w.shape[0]) + w.astype("<f4").tobytes() + b.astype("<f4").tobytes()
        test_obs = np.asarray(test_obs, np.float32)
        out += test_obs.astype("<f4").tobytes() + self(test_obs).astype("<f4").tobytes()
        out += struct.pack("<I", zlib.crc32(out))
        with open(path, "wb") as f:
            f.write(out)

    @classmethod
    def load(cls, path):
        with open(path, "rb") as f:
            raw = f.read()
        if raw[:4] != b"PGPL" or zlib.crc32(raw[:-4]) != struct.unpack("<I", raw[-4:])[0]:
            raise ValueError(f"{path} is damaged or not a policy file")
        version, n_obs, n_act, n_layers, activation, _ = struct.unpack_from("<6H", raw, 4)
        if version != 1:
            raise ValueError(f"unknown policy file version {version}")
        at = 16

        def take(count):
            nonlocal at
            at += 4 * count
            return np.frombuffer(raw, "<f4", count, at - 4 * count).copy()
        gait = take(1)[0]
        scale, pose, mean, std = take(n_act), take(n_act), take(n_obs), take(n_obs)
        layers = []
        for _ in range(n_layers):
            a, b = struct.unpack_from("<2H", raw, at)
            at += 4
            layers.append((take(a * b).reshape(b, a), take(b)))
        policy = cls(layers, mean, std, scale, pose, gait, activation)
        test_obs, test_act = take(n_obs), take(n_act)
        if at != len(raw) - 4 or np.abs(policy(test_obs) - test_act).max() > 1e-3:
            raise ValueError(f"{path}: the built-in test case does not match")
        return policy
