# Teaching the penguin to walk

A thousand simulated penguins practise at once, and what they learn becomes a small file that runs on the real one.

- **New to this?** Read [how the penguin learns](docs/rl-lesson.md).
- **On a Mac:** follow [the Mac guide](docs/setup-mac.md). Start here.
- **On a Windows PC with an NVIDIA card:** follow [the Windows guide](docs/setup-windows-wsl2.md), if the Mac is too slow.

## Commands

| Command | What it does |
| --- | --- |
| `uv run penguin benchmark` | Times your computer and estimates a full training run |
| `uv run penguin train --name first` | Trains. Add `--steps 2e6` for a quick try |
| `uv run penguin test runs/first/policy.bin` | Tries the result on 20 new penguins |
| `uv run penguin video runs/first/policy.bin` | Films it |

## Files

| File | What is inside |
| --- | --- |
| [penguin.toml](penguin.toml) | Every size, weight, reward and setting. **This is the file to change** |
| [src/penguin_rl/model.py](src/penguin_rl/model.py) | Builds the simulated penguin |
| [src/penguin_rl/env.py](src/penguin_rl/env.py) | The task: what it senses, does and is rewarded for |
| [src/penguin_rl/ppo.py](src/penguin_rl/ppo.py) | The learning method |
| [src/penguin_rl/engines.py](src/penguin_rl/engines.py) | Runs the physics on a processor or an NVIDIA card |
| [src/penguin_rl/deploy.py](src/penguin_rl/deploy.py) | Rehearses the finished file the way the firmware will run it |
| [experiments/](experiments/) | Small changes to try, such as rewards switched off |
| [docs/policy-interface.md](docs/policy-interface.md) | The agreement with the firmware |

## Where this stands

It works in simulation. No real robot has used it yet. This is [policies/walk-v1.bin](policies/walk-v1.bin), from one full run of 60 million ticks, tested on 20 new penguins of different weight, grip and motor strength:

| Asked for | Stayed up for 15 s | What it did |
| --- | --- | --- |
| Stand still | 20 of 20 | Stood still |
| Forward, 8 cm/s | 20 of 20 | 8.9 cm/s |
| Forward, 4 cm/s | 20 of 20 | 3.6 cm/s |
| Backward, 4 cm/s | 20 of 20 | 2.0 cm/s, its weakest move |
| Turn left or right, 29 degrees a second | 40 of 40 | 21 to 23 degrees a second |

The feet lift about 1 cm. Hip effort is 0.6 to 1.4 times what the servos can sustain, highest while standing in this run, so watch their temperature on the real robot.

What the simulation leaves out: play in the servo gears, uneven floors, and how the real servo behaves. Its stiffness and friction are guesses until one is measured.

## Credit

Pollen Robotics' [microduck_rl](https://github.com/pollen-robotics/microduck_rl) (Apache 2.0) showed which rewards and randomization work for a robot this small. The code here is our own. It uses [MuJoCo](https://mujoco.org), [MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) and [PyTorch](https://pytorch.org).
