"""Commands: penguin benchmark | train | export | test | video"""
import argparse
import datetime
import os
import platform
import sys
import time
from pathlib import Path

import numpy as np
import torch

from . import config, engines
from . import model as pm
from .deploy import Rehearsal
from .env import PenguinEnv
from .policy_file import Policy
from .ppo import Actor, Trainer

RUNS = Path(__file__).resolve().parents[2] / "runs"
# What `penguin test` asks for: (name, forward m/s, turn rad/s)
TESTS = [("stand still", 0, 0), ("walk forward", 0.08, 0), ("walk slowly", 0.04, 0), ("walk backward", -0.05, 0),
         ("turn left", 0, 0.5), ("turn right", 0, -0.5), ("curve left", 0.06, 0.3)]


def pick_device(name):
    if name == "auto":
        name = "gpu" if torch.cuda.is_available() else "cpu"
    if name == "gpu":
        if not torch.cuda.is_available():
            sys.exit("No NVIDIA graphics card found. Use --device cpu, or see docs/setup-windows-wsl2.md.")
        return "cuda:0"
    return "cpu"


def make_trainer(cfg, args, out=None):
    device = pick_device(args.device)
    n = args.robots or cfg["ppo"]["robots_cpu" if device == "cpu" else "robots_gpu"]
    torch.manual_seed(args.seed)
    print(f"Building {n} slightly different penguins on {'the processor' if device == 'cpu' else torch.cuda.get_device_name(0)}...", flush=True)
    engine = engines.make_engine(pm.random_models(cfg, n, np.random.default_rng(args.seed)), device)
    return Trainer(cfg, PenguinEnv(cfg, engine, seed=args.seed), out)


def train(args):
    cfg = config.load(args.experiment)
    out = RUNS / (args.name or datetime.datetime.now().strftime("%Y-%m-%d_%H-%M"))
    resume = out / "latest.pt"
    if resume.exists() and not args.resume:
        sys.exit(f"{out} already exists. Add --resume to continue it, or choose another --name.")
    out.mkdir(parents=True, exist_ok=True)
    trainer = make_trainer(cfg, args, out)
    if args.resume:
        if not resume.exists():
            sys.exit(f"Nothing to resume: {resume} does not exist.")
        trainer.load(resume)
        print(f"Continuing from {trainer.steps / 1e6:.1f}M ticks")
    total = int(args.steps or cfg["ppo"]["total_steps"])
    if args.start_from and not args.resume:
        # Begin with a walk that already works, and do only the last sixth of a full run.
        trainer.load(args.start_from)
        trainer.steps = total * 5 // 6
        print(f"Starting from {args.start_from}, with {(total - trainer.steps) / 1e6:.0f}M ticks to go")
    try:
        trainer.train(total)
    except KeyboardInterrupt:
        trainer.save(resume)
        print(f"\nStopped and saved. Continue with: uv run penguin train --name {out.name} --resume")
        return
    export_file(resume, out / "policy.bin")
    print(f"Next: uv run penguin test {out / 'policy.bin'}")


def benchmark(args):
    cfg = config.load()
    trainer = make_trainer(cfg, args)
    batch, _ = trainer.collect()  # warm up
    trainer.learn(batch)
    start, first, collect = time.time(), trainer.steps, 0.0
    while time.time() - start < args.seconds:
        t = time.time()
        batch, _ = trainer.collect()
        collect += time.time() - t
        trainer.learn(batch)
    took = time.time() - start
    rate = (trainer.steps - first) / took
    total = cfg["ppo"]["total_steps"]
    print(f"\nComputer          {platform.system()} {platform.machine()}, {os.cpu_count()} cores")
    print(f"Simulated ticks   {rate:,.0f} per second ({collect / took:.0%} simulating, {1 - collect / took:.0%} learning)")
    print(f"Full training     {total / 1e6:.0f} million ticks, about {total / rate / 60:.0f} minutes at this speed")


def export_file(checkpoint, path):
    saved = torch.load(checkpoint, map_location="cpu", weights_only=True)
    cfg = saved["config"]
    actor = Actor(cfg["ppo"]["hidden"])
    actor.load_state_dict(saved["actor"])
    linear = [m for m in actor.net if isinstance(m, torch.nn.Linear)]
    layers = [(m.weight.detach().numpy(), m.bias.detach().numpy()) for m in linear]
    std, c = actor.obs_std.numpy(), cfg["control"]
    policy = Policy(layers, np.zeros_like(std), std, np.radians(c["action_scale"] * 2), np.radians(c["default_pose"] * 2), c["gait_hz"])
    test = np.random.default_rng(0).normal(0, 0.5, len(std)).astype(np.float32) * std
    policy.save(path, test)
    # Check the finished file against the original network before trusting it.
    policy, x = Policy.load(path), np.random.default_rng(1).normal(0, 1, (200, len(std))).astype(np.float32) * std
    with torch.no_grad():
        expected = actor(torch.from_numpy(x)).clamp(-1, 1).numpy()
    worst = max(np.abs(policy(a) - b).max() for a, b in zip(x, expected))
    if worst > 1e-3:
        sys.exit(f"The exported file does not match the trained network (difference {worst:.4f})")
    print(f"Wrote {path}: {policy.parameters:,} numbers, {path.stat().st_size / 1024:.0f} kB, matches the trained network")


def one_test(job):
    """One simulated penguin following one request. Returns None if it falls."""
    path, seconds, speed, turn, i, trials, experiment = job
    cfg, policy = config.load(experiment), Policy.load(path)
    m = pm.random_models(cfg, trials, np.random.default_rng(1234))[i]
    sim = Rehearsal(cfg, policy, m, seed=i, delay=0.020 * i / max(1, trials - 1))
    moved, last = 0.0, sim.d.qpos[:2].copy()
    for _ in range(round(seconds / sim.dt)):
        if not sim.tick(speed, turn):
            return None
        now = sim.d.qpos[:2].copy()
        moved += (now - last) @ [np.cos(sim._yaw), np.sin(sim._yaw)]
        last = now
    load = np.sqrt(np.square(np.array(sim.torques)).mean(0)).max() / cfg["servo"]["rated_torque"]
    return moved / seconds, sim.yaw_total / seconds, load, np.percentile(sim.lifts, 90) * 1000


def test(args):
    from concurrent.futures import ProcessPoolExecutor
    print(f"{args.trials} different penguins per test, {args.seconds:.0f} s each, physics and code separate from training\n")
    print("request         stayed up   asked            did                      turn error  foot lift   busiest servo: average, worst")
    problems = []
    jobs = [(args.policy, args.seconds, v, w, i, args.trials, args.experiment) for _, v, w in TESTS for i in range(args.trials)]
    with ProcessPoolExecutor() as pool:
        results = pool.map(one_test, jobs)
        for name, speed, turn in TESTS:
            good = [r for r in (next(results) for _ in range(args.trials)) if r]
            did = "fell every time"
            if good:
                moved, turned, load, lift = np.array(good).T
                # The average turn hides penguins that drift left and right, so show the typical error too.
                drift = np.degrees(np.abs(turned - turn).mean())
                did = (f"{moved.mean() * 100:+5.1f} cm/s {np.degrees(turned.mean()):+4.0f} deg/s   {drift:4.1f} deg/s  "
                       f"{lift.mean():4.1f} mm     {load.mean():.1f}x, {load.max():.1f}x")
            print(f"{name:15s} {len(good):3d} of {args.trials:<3d}  {speed * 100:+5.1f} cm/s {np.degrees(turn):+4.0f} deg/s   {did}", flush=True)
            if len(good) < 0.9 * args.trials:
                problems.append(f"{name}: falls too often")
            elif speed and moved.mean() / speed < 0.6 or turn and turned.mean() / turn < 0.6:
                problems.append(f"{name}: does less than 60% of what was asked")
            if good and load.max() > 1.5:
                problems.append(f"{name}: strains the busiest servo of at least one penguin")
            if good and not turn and drift > 5:
                problems.append(f"{name}: drifts off course")
    print("\nPassed every check in simulation." if not problems else "\nNot good enough yet:\n  " + "\n  ".join(problems))


def video(args):
    """Films one policy, or several side by side doing the same routine."""
    import imageio
    import mujoco
    cfg, files = config.load(args.experiment), [Path(x) for x in args.policy]
    sims = [Rehearsal(cfg, Policy.load(x), seed=1) for x in files]
    script = [("stand", 2, 0, 0), ("walk", 6, .08, 0), ("turn left", 4, 0, .5), ("turn right", 4, 0, -.5), ("curve", 5, .06, .3), ("stand", 2, 0, 0)]
    out = Path(args.out or (files[0].with_suffix(".mp4") if len(sims) == 1 else RUNS / "compare.mp4"))
    width = 640 if len(sims) == 1 else 480
    renderers = [mujoco.Renderer(s.m, 480, width) for s in sims]
    cam = mujoco.MjvCamera()
    cam.distance, cam.elevation, cam.azimuth = 0.65, -14, 145
    print("Left to right: " + ", ".join(x.parent.name for x in files))
    with imageio.get_writer(out, fps=25, macro_block_size=8) as film:
        for name, seconds, speed, turn in script:
            start = [s.d.qpos[:2].copy() for s in sims]
            for k in range(round(seconds / sims[0].dt)):
                for s in sims:
                    if not s.fell:  # a fallen penguin stays frozen in the picture
                        s.tick(speed, turn)
                if k % 2 == 0:
                    frames = []
                    for s, r in zip(sims, renderers):
                        cam.lookat[:] = [s.d.qpos[0], s.d.qpos[1], 0.09]
                        r.update_scene(s.d, cam)
                        frames.append(r.render())
                    film.append_data(np.hstack(frames))
            print(f"{name:10s} " + "   ".join("fell" if s.fell else f"moved {np.linalg.norm(s.d.qpos[:2] - p) * 100:4.1f} cm" for s, p in zip(sims, start)))
    for r in renderers:
        r.close()
    print(f"Wrote {out}")


def main():
    p = argparse.ArgumentParser(prog="penguin", description="Teach the simulated penguin to walk.")
    sub = p.add_subparsers(required=True, metavar="command")
    for name, func, text in (("benchmark", benchmark, "time this computer for about a minute"), ("train", train, "learn to walk")):
        s = sub.add_parser(name, help=text)
        s.set_defaults(func=func)
        s.add_argument("--device", choices=["auto", "cpu", "gpu"], default="auto")
        s.add_argument("--robots", type=int, help="penguins simulated at once")
        s.add_argument("--seed", type=int, default=1)
        if name == "benchmark":
            s.add_argument("--seconds", type=float, default=60)
        else:
            s.add_argument("--experiment", help="use the changes in experiments/<this>.toml")
            s.add_argument("--name", help="folder name under runs/")
            s.add_argument("--steps", type=float, help="ticks to train for, for example 2e6 for a quick try")
            s.add_argument("--resume", action="store_true")
            s.add_argument("--start-from", help="begin with a saved walk, such as policies/walk-v3.pt, instead of from nothing")
    s = sub.add_parser("export", help="turn a checkpoint into policy.bin")
    s.add_argument("checkpoint", type=Path)
    s.add_argument("--out", type=Path)
    s.set_defaults(func=lambda a: export_file(a.checkpoint, a.out or a.checkpoint.with_name("policy.bin")))
    s = sub.add_parser("test", help="rehearse policy.bin on many different penguins")
    s.add_argument("policy")
    s.add_argument("--experiment", help="test on the penguin described in experiments/<this>.toml")
    s.add_argument("--trials", type=int, default=20)
    s.add_argument("--seconds", type=float, default=15)
    s.set_defaults(func=test)
    s = sub.add_parser("video", help="film policy.bin, or several side by side")
    s.add_argument("policy", nargs="+")
    s.add_argument("--experiment", help="film the penguin described in experiments/<this>.toml")
    s.add_argument("--out")
    s.set_defaults(func=video)
    args = p.parse_args()
    args.func(args)
