# Teaching the penguin to walk

A thousand simulated penguins practise at once, and what they learn becomes a small file that runs on the real one.

- **New to this?** Read [how the penguin learns](docs/rl-lesson.md).
- **On a Mac:** follow [the Mac guide](docs/setup-mac.md). Start here.
- **On a Windows PC with an NVIDIA card:** follow [the Windows guide](docs/setup-windows-wsl2.md), if the Mac is too slow.

## Commands

| Command | What it does |
| --- | --- |
| `uv run penguin benchmark` | Times your computer and estimates a full training run |
| `uv run penguin train --name first --start-from policies/walk-v2.pt` | Trains a little more, starting from the walk that works. Do this after a change |
| `uv run penguin train --name scratch` | Trains from nothing, six times as long |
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

It works in simulation. No real robot has used it yet. This is [policies/walk-v2.bin](policies/walk-v2.bin), tested on 20 new penguins of different weight, grip, motor strength and reaction time:

| Asked for | Stayed up for 15 s | What it did | Hardest-working servo, average and worst penguin |
| --- | --- | --- | --- |
| Stand still | 20 of 20 | Stood still | 0.2, 0.4 |
| Forward, 8 cm/s | 20 of 20 | 8.1 cm/s | 1.2, 2.1 |
| Forward, 4 cm/s | 19 of 20 | 4.2 cm/s | 1.0, 1.7 |
| Backward, 5 cm/s | 19 of 20 | 3.3 cm/s, its weakest move | 1.2, 2.2 |
| Turn left or right, 29 degrees a second | 39 of 40 | 25 to 26 degrees a second | 1.1, 2.1 |
| Forward in a curve, 6 cm/s | 19 of 20 | 5.6 cm/s | 1.2, 2.0 |

In the last column, 1 is what the servo can keep up without overheating. Standing is well below it. Walking is around it, and well above it for penguins whose servos are much stiffer or slower to react than we expect. Measure a real servo before trusting this.

It also passes the 66 checks in the robot's own code ([sim_test.py](../../firmware/shared/test/sim_test.py)), some of them at five different delays between sensing and moving. There the effort is at most 0.1 standing and 1.1 walking forward. By itself it wanders off course by a few degrees a second. The firmware steers it straight.

The first walk, [walk-v1.bin](policies/walk-v1.bin), is kept for comparison only. It rocks while standing, and at some delays it falls.

The firmware also has a stricter check for real robots, which counts turning. walk-v2 passes it when commands reach the servos within 10 thousandths of a second, but strains them while turning at 14 and 18.

**Training it yourself.** The short run in the Mac guide starts from walk-v2. We tried it: 140 of 140 penguins stayed up, with speeds much like the table. It failed one of the 66 checks in the robot's own code, a fall after quick changes of order, so results vary from run to run. Training from nothing with the present settings has not reached a walk this good yet.

What the simulation leaves out: play in the servo gears, uneven floors, and how the real servo behaves. Its stiffness and friction are guesses until one is measured.

## Credit

Pollen Robotics' [microduck_rl](https://github.com/pollen-robotics/microduck_rl) (Apache 2.0) showed which rewards and randomization work for a robot this small. The code here is our own. It uses [MuJoCo](https://mujoco.org), [MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) and [PyTorch](https://pytorch.org).
