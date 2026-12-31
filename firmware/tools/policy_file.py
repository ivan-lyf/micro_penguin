# SPDX-License-Identifier: MIT
"""Write and check policy.bin, the file that carries a trained walk to the robot.

Needs only numpy. The format is described in firmware/shared/policy-format.md.

    python policy_file.py check policy.bin
    python policy_file.py clear policy.bin     # mark it as ready for a real robot
    python policy_file.py demo policy.bin      # a policy that only balances, for testing
"""
import pathlib
import struct
import sys
import zlib

import numpy as np

OBS, ACT = 29, 6
ACTIVATIONS = {"tanh": 0, "elu": 1, "relu": 2}
STAND = [0.0584, -0.1796, -0.0662, -0.0584, -0.1796, -0.0662]


def _bend(x, kind):
    if kind == 0:
        return np.tanh(x)
    if kind == 1:
        return np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
    return np.maximum(x, 0)


def run(policy, obs):
    """Work out the action exactly as the robot does."""
    x = np.clip((np.asarray(obs, np.float32) - policy["mean"]) / policy["std"], -5, 5)
    for i, (w, b) in enumerate(policy["layers"]):
        x = w @ x + b
        if i + 1 < len(policy["layers"]):
            x = _bend(x, policy["activation"])
    return np.clip(x, -1, 1).astype(np.float32)


def pack(layers, activation, gait_hz, action_scale, default_pose, mean, std, test_obs=None):
    """layers is a list of (weights[out][in], bias[out]). Returns the file's bytes."""
    f = lambda a, n=None: np.asarray(a, "<f4").reshape(-1 if n is None else n)
    p = {"layers": [(np.asarray(w, np.float32), f(b)) for w, b in layers],
         "activation": ACTIVATIONS[activation], "gait_hz": float(gait_hz),
         "scale": f(action_scale, ACT), "pose": f(default_pose, ACT),
         "mean": f(mean, OBS), "std": f(std, OBS)}
    if test_obs is None:
        test_obs = p["mean"] + p["std"] * np.random.default_rng(0).normal(size=OBS) * 0.5
    test_obs = f(test_obs, OBS)
    out = b"PGPL" + struct.pack("<6H", 1, OBS, ACT, len(layers), p["activation"], 0)
    out += struct.pack("<f", p["gait_hz"])
    out += b"".join(p[k].tobytes() for k in ("scale", "pose", "mean", "std"))
    for w, b in p["layers"]:
        assert w.ndim == 2 and w.shape[0] == len(b), "weights must be [out][in]"
        out += struct.pack("<2H", w.shape[1], w.shape[0]) + w.astype("<f4").tobytes() + b.tobytes()
    out += test_obs.tobytes() + run(p, test_obs).astype("<f4").tobytes()
    out += struct.pack("<I", zlib.crc32(out))
    unpack(out)
    return out


def unpack(data):
    """Read a file back, raising ValueError if the robot would refuse it."""
    if data[:4] != b"PGPL":
        raise ValueError("not a policy file")
    ver, obs, act, n, activation, mark = struct.unpack_from("<6H", data, 4)
    if (ver, obs, act) != (1, OBS, ACT) or not 1 <= n <= 4 or activation > 2 or mark > 1:
        raise ValueError("wrong version, sizes or activation")
    at = 16

    def take(count):
        nonlocal at
        a = np.frombuffer(data, "<f4", count, at)
        at += 4 * count
        return a

    p = {"activation": activation, "cleared": mark == 1, "gait_hz": float(take(1)[0]), "scale": take(ACT),
         "pose": take(ACT), "mean": take(OBS), "std": take(OBS), "layers": []}
    width = OBS
    for _ in range(n):
        i, o = struct.unpack_from("<2H", data, at)
        at += 4
        if i != width or not 1 <= o <= 256:
            raise ValueError("layer sizes don't match")
        p["layers"].append((take(i * o).reshape(o, i), take(o)))
        width = o
    if width != ACT:
        raise ValueError("the last layer must have 6 outputs")
    p["test_obs"], p["test_action"] = take(OBS), take(ACT)
    if struct.unpack_from("<I", data, at)[0] != zlib.crc32(data[:at]):
        raise ValueError("checksum is wrong")
    if not 0 <= p["gait_hz"] <= 5 or (p["std"] < 1e-6).any():
        raise ValueError("gait frequency or normalisation is out of range")
    if np.abs(run(p, p["test_obs"]) - p["test_action"]).max() > 1e-3:
        raise ValueError("worked example gives a different answer")
    return p


def clear(data):
    """Mark a policy as ready for a real robot. The body chip refuses to use any other."""
    unpack(data)
    data = data[:14] + struct.pack("<H", 1) + data[16:-4]
    data += struct.pack("<I", zlib.crc32(data))
    unpack(data)
    return data


def demo():
    """One layer, set by hand: lean one way and the ankles and hips push back."""
    w = np.zeros((ACT, OBS))
    w[[2, 5], 3], w[[2, 5], 1] = 0.76584 / 0.5, 0.04978 / 0.5   # pitch: gravity x, gyro y
    w[[0, 3], 4], w[[0, 3], 0] = 0.56794 / 0.5, -0.02394 / 0.5  # roll: gravity y, gyro x
    return pack([(w, np.zeros(ACT))], "elu", 1.6, [0.5] * ACT, STAND, np.zeros(OBS), np.ones(OBS))


if __name__ == "__main__":
    if len(sys.argv) != 3 or sys.argv[1] not in ("check", "clear", "demo"):
        sys.exit(__doc__)
    if sys.argv[1] == "demo":
        open(sys.argv[2], "wb").write(demo())
    if sys.argv[1] == "clear":
        path = pathlib.Path(sys.argv[2])
        path.write_bytes(clear(path.read_bytes()))
    p = unpack(open(sys.argv[2], "rb").read())
    sizes = [OBS] + [len(b) for _, b in p["layers"]]
    print("ok:", "-".join(map(str, sizes)), "gait", round(p["gait_hz"], 2), "Hz,", "cleared for a real robot" if p["cleared"] else "SIMULATION ONLY")
