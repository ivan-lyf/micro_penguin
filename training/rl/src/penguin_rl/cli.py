"""Commands: penguin benchmark | train | export | test | video"""
import argparse
import copy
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
TESTS = [("stand still", 0, 0), ("walk forward", 0.08, 0), ("walk slowly", 0.04, 0), ("walk backward", -0.04, 0),
         ("turn left", 0, 0.6), ("turn right", 0, -0.6), ("curve left", 0.06, 0.3)]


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
    cfg = config.load(args.config)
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
    try:
        trainer.train(int(args.steps or cfg["ppo"]["total_steps"]))
    except KeyboardInterrupt:
        trainer.save(resume)
        print(f"\nStopped and saved. Continue with: uv run penguin train --name {out.name} --resume")
        return
    export_file(resume, out / "policy.bin")
    print(f"Next: uv run penguin test {out / 'policy.bin'}")


def benchmark(args):
    cfg = config.load(args.config)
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


def test(args):
    cfg, policy = config.load(args.config), Policy.load(args.policy)
    rated = cfg["servo"]["rated_torque"]
    print(f"{args.trials} different penguins per test, {args.seconds:.0f} s each, physics and code separate from training\n")
    print("request         stayed up   asked            did              hip load vs rating")
    ok = True
    for name, speed, turn in TESTS:
        models = pm.random_models(cfg, args.trials, np.random.default_rng(1234))
        up, moved, turned, load = 0, [], [], []
        for i, m in enumerate(models):
            sim = Rehearsal(cfg, policy, m, seed=i, delay=0.020 * i / max(1, args.trials - 1))
            path, last = 0.0, sim.d.qpos[:2].copy()
            for _ in range(round(args.seconds / sim.dt)):
                if not sim.tick(speed, turn):
                    break
                now = sim.d.qpos[:2].copy()
                path += (now - last) @ [np.cos(sim._yaw), np.sin(sim._yaw)]
                last = now
            up += not sim.fell
            if not sim.fell:
                moved.append(path / args.seconds)
                turned.append(sim.yaw_total / args.seconds)
                load.append(np.sqrt(np.square(np.array(sim.torques)[:, [0, 1, 3, 4]]).mean(0)).max() / rated)
        did = f"{np.mean(moved) * 100:+5.1f} cm/s {np.degrees(np.mean(turned)):+4.0f} deg/s   {np.mean(load):.1f}x" if moved else "fell every time"
        print(f"{name:15s} {up:3d} of {args.trials:<3d}  {speed * 100:+5.1f} cm/s {np.degrees(turn):+4.0f} deg/s   {did}")
        ok &= up >= 0.9 * args.trials
    print("\nReady to try on a robot that is held up by hand." if ok else "\nNot reliable yet. Train longer or look at the rewards.")


def video(args):
    import imageio
    import mujoco
    cfg, policy = config.load(args.config), Policy.load(args.policy)
    sim = Rehearsal(cfg, policy, seed=1)
    script = [("stand", 2, 0, 0), ("walk", 6, .08, 0), ("turn left", 4, 0, .6), ("turn right", 4, 0, -.6), ("curve", 5, .06, .3), ("stand", 2, 0, 0)]
    out = Path(args.out or Path(args.policy).with_suffix(".mp4"))
    cam = mujoco.MjvCamera()
    cam.distance, cam.elevation, cam.azimuth = 0.65, -14, 145
    with mujoco.Renderer(sim.m, 480, 640) as renderer, imageio.get_writer(out, fps=25) as film:
        for name, seconds, speed, turn in script:
            for k in range(round(seconds / sim.dt)):
                sim.tick(speed, turn)
                if k % 2 == 0:
                    cam.lookat[:] = [sim.d.qpos[0], sim.d.qpos[1], 0.09]
                    renderer.update_scene(sim.d, cam)
                    film.append_data(renderer.render())
            print(f"{name}: {'fell' if sim.fell else 'fine'}")
    print(f"Wrote {out}")


def main():
    p = argparse.ArgumentParser(prog="penguin", description="Teach the simulated penguin to walk.")
    p.add_argument("--config", help="another penguin.toml")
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
            s.add_argument("--name", help="folder name under runs/")
            s.add_argument("--steps", type=float, help="ticks to train for, for example 2e6 for a quick try")
            s.add_argument("--resume", action="store_true")
    s = sub.add_parser("export", help="turn a checkpoint into policy.bin")
    s.add_argument("checkpoint", type=Path)
    s.add_argument("--out", type=Path)
    s.set_defaults(func=lambda a: export_file(a.checkpoint, a.out or a.checkpoint.with_name("policy.bin")))
    s = sub.add_parser("test", help="rehearse policy.bin on many different penguins")
    s.add_argument("policy")
    s.add_argument("--trials", type=int, default=20)
    s.add_argument("--seconds", type=float, default=15)
    s.set_defaults(func=test)
    s = sub.add_parser("video", help="film policy.bin")
    s.add_argument("policy")
    s.add_argument("--out")
    s.set_defaults(func=video)
    args = p.parse_args()
    args.func(args)
