"""PPO: the learning method. Read docs/rl-lesson.md first, then this file from top to bottom.

One update does four things:
  1. collect   every penguin acts for 24 ticks, with some randomness, and we record everything
  2. judge     work out which actions turned out better than the critic expected (the "advantage")
  3. learn     make the better-than-expected actions more likely, in small safe steps
  4. repeat
"""
import json
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

from .env import ACT_DIM, OBS_DIM, OBS_STD, mirror_act, mirror_obs


def network(sizes):
    layers = []
    for a, b in zip(sizes[:-1], sizes[1:]):
        layers += [nn.Linear(a, b), nn.ELU()]
    return nn.Sequential(*layers[:-1])


class Actor(nn.Module):
    """The policy: 29 sensor numbers in, 6 joint movements out. This is the part that goes on the robot."""

    def __init__(self, hidden, start_noise=0.6):
        super().__init__()
        self.register_buffer("obs_std", torch.tensor(OBS_STD))
        self.net = network([OBS_DIM, *hidden, ACT_DIM])
        with torch.no_grad():
            self.net[-1].weight *= 0.01  # begin by barely moving
        self.noise_limits = (0.2, start_noise)
        self.log_std = nn.Parameter(torch.full((ACT_DIM,), start_noise).log())

    def forward(self, obs):
        return self.net((obs / self.obs_std).clamp(-5, 5))

    def noise(self):
        """How much it experiments while training. The robot uses none.
        The limits shrink late in training, when it polishes."""
        return self.log_std.exp()

    @torch.no_grad()
    def limit_noise(self):
        # Moves the number itself back inside. Clamping it only where it is used would cut off its
        # learning signal at the limit, and a joint that got there would stay fully random for good.
        self.log_std.clamp_(*np.log(self.noise_limits))

    def distribution(self, obs):
        return torch.distributions.Normal(self(obs), self.noise())


class Trainer:
    def __init__(self, cfg, env, out: Path | None = None):
        self.cfg, self.p, self.env, self.out, self.dev = cfg, cfg["ppo"], env, out, env.dev
        self.actor = Actor(self.p["hidden"], self.p["start_noise"]).to(self.dev)
        self.critic = network([env.critic_obs().shape[1], *self.p["critic_hidden"], 1]).to(self.dev)
        self.params = [*self.actor.parameters(), *self.critic.parameters()]
        self.lr = self.p["learning_rate"]
        self.optim = torch.optim.Adam(self.params, lr=self.lr)
        self.updates, self.steps, self.polish = 0, 0, 0.0

    # ---- 1. collect and 2. judge ----------------------------------------------------------
    @torch.no_grad()
    def collect(self):
        env, T, gamma, lam = self.env, self.p["steps_per_update"], self.p["gamma"], self.p["lam"]
        keep = {k: [] for k in ("obs", "critic_obs", "act", "logp", "mean", "value", "reward", "done")}
        falls, points = 0.0, {}
        env.strictness = min(1.0, 0.2 + 0.8 * self.steps / self.p["gentle_start"])
        # Heat costs little until it can walk. If living costs more points than it earns, falling over early pays.
        begin, full = self.p["heat_matters"]
        env.heat_strictness = min(1.0, max(0.05, (self.steps - begin) / (full - begin)))
        end = self.p["final_noise"]
        self.actor.noise_limits = tuple(x + self.polish * (y - x) for x, y in ((self.p["least_noise"], end), (self.p["start_noise"], 2 * end)))
        self.actor.limit_noise()
        for _ in range(T):
            obs, cobs = env.obs(), env.critic_obs()
            dist = self.actor.distribution(obs)
            act = dist.sample()
            value = self.critic(cobs).squeeze(1)
            reward, done, info = env.step(act)
            if info["final_critic"] is not None:
                # Running out of time is not a failure, so count the points it would still have earned.
                future = self.critic(info["final_critic"]).squeeze(1)
                reward = reward + gamma * future * info["timeout"]
            for k, v in dict(obs=obs, critic_obs=cobs, act=act, logp=dist.log_prob(act).sum(1), mean=dist.mean,
                             value=value, reward=reward, done=done.float()).items():
                keep[k].append(v)
            falls += info["fell"].float().mean().item()
            for k, v in env.totals.items():
                points[k] = points.get(k, 0) + float(v) / T / env.dt
        batch = {k: torch.stack(v) for k, v in keep.items()}
        # Work backwards in time. advantage = how much better things went than the critic predicted.
        next_value, running = self.critic(env.critic_obs()).squeeze(1), 0
        adv = torch.zeros_like(batch["reward"])
        for t in reversed(range(T)):
            alive = 1 - batch["done"][t]
            surprise = batch["reward"][t] + gamma * next_value * alive - batch["value"][t]
            running = surprise + gamma * lam * alive * running
            adv[t], next_value = running, batch["value"][t]
        batch["adv"], batch["ret"] = adv, adv + batch["value"]
        self.steps += T * env.n
        points["seconds_between_falls"] = env.dt * T / max(falls, 1e-9) if falls else float("inf")
        return {k: v.flatten(0, 1) for k, v in batch.items()}, points

    # ---- 3. learn -------------------------------------------------------------------------
    def learn(self, b):
        p, total = self.p, len(b["obs"])
        adv = (b["adv"] - b["adv"].mean()) / (b["adv"].std() + 1e-8)
        old_std = self.actor.noise().detach().clone()
        kls = []
        for _ in range(p["epochs"]):
            for idx in torch.randperm(total, device=self.dev).chunk(p["minibatches"]):
                obs, act, old_logp, a = b["obs"][idx], b["act"][idx], b["logp"][idx], adv[idx]
                dist = self.actor.distribution(obs)
                # The same experience seen in a mirror: left and right swapped.
                mirrored = self.actor.distribution(mirror_obs(obs))
                logp = torch.cat([dist.log_prob(act).sum(1), mirrored.log_prob(mirror_act(act)).sum(1)])
                ratio = (logp - old_logp.repeat(2)).exp()
                a2 = a.repeat(2)
                # The heart of PPO: follow the advantage, but ignore gains from changing the
                # policy by more than 20 %, because the recorded data no longer describes it.
                policy_loss = -torch.min(ratio * a2, ratio.clamp(1 - p["clip"], 1 + p["clip"]) * a2).mean()
                value = self.critic(b["critic_obs"][idx]).squeeze(1)
                near = b["value"][idx] + (value - b["value"][idx]).clamp(-p["clip"], p["clip"])
                value_loss = torch.max((value - b["ret"][idx]) ** 2, (near - b["ret"][idx]) ** 2).mean()
                loss = policy_loss + value_loss - p["entropy"] * (1 - self.polish) * dist.entropy().sum(1).mean()
                with torch.no_grad():  # how far has the policy moved from the one that collected the data?
                    std = dist.stddev[0]
                    kl = ((std / old_std).log() + (old_std**2 + (dist.mean - b["mean"][idx]) ** 2) / (2 * std**2) - 0.5).sum(1).mean().item()
                kls.append(kl)
                self.lr = max(self.lr / 1.5, 1e-5) if kl > 2 * p["target_kl"] else min(self.lr * 1.5, 3e-3) if kl < p["target_kl"] / 2 else self.lr
                for g in self.optim.param_groups:
                    g["lr"] = self.lr
                self.optim.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(self.params, 1.0)
                self.optim.step()
                self.actor.limit_noise()
        return sum(kls) / len(kls)

    # ---- 4. repeat ------------------------------------------------------------------------
    def train(self, total_steps, log_every=10):
        start, first = time.time(), self.steps
        while self.steps < total_steps:
            # Discover during the first half, then experiment less and less until 80 % of the way.
            self.polish = min(1.0, max(0.0, (self.steps / total_steps - 0.5) / 0.3))
            batch, points = self.collect()
            kl = self.learn(batch)
            self.updates += 1
            finished = self.steps >= total_steps
            if self.updates % log_every == 0 or finished:
                rate = (self.steps - first) / (time.time() - start)
                left = (total_steps - self.steps) / rate / 60
                row = {"update": self.updates, "steps": self.steps, "points_per_second": sum(v for k, v in points.items() if k != "seconds_between_falls"),
                       "steps_per_second": rate, "kl": kl, "noise": self.actor.noise().mean().item(), **points}
                score = lambda name: f"{points[name] / weight:4.0%}" if (weight := self.cfg["rewards"][name]) else " off"
                print(f"{self.steps / 1e6:6.1f}M ticks | points {row['points_per_second']:6.2f} | speed {score('track_speed')}"
                      f" | turn {score('track_turn')} | steps {score('stepping')}"
                      f" | {points['seconds_between_falls']:6.1f} s between falls | {left:4.0f} min left", flush=True)
                if self.out:
                    with open(self.out / "log.jsonl", "a") as f:
                        f.write(json.dumps(row) + "\n")
            if self.out and (self.updates % 100 == 0 or finished):
                self.save(self.out / "latest.pt")

    def save(self, path):
        tmp = Path(str(path) + ".tmp")
        torch.save({"actor": self.actor.state_dict(), "critic": self.critic.state_dict(), "optim": self.optim.state_dict(),
                    "updates": self.updates, "steps": self.steps, "lr": self.lr, "config": self.cfg}, tmp)
        tmp.replace(path)

    def load(self, path):
        saved = torch.load(path, map_location=self.dev, weights_only=True)
        self.actor.load_state_dict(saved["actor"])
        self.critic.load_state_dict(saved["critic"])
        self.optim.load_state_dict(saved["optim"])
        self.updates, self.steps, self.lr = saved["updates"], saved["steps"], saved["lr"]
