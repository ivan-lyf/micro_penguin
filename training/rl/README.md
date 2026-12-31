# Teaching the penguin to walk

A thousand simulated penguins practise at once, and what they learn becomes a small file that runs on the real one.

- **New to this?** Read [how the penguin learns](docs/rl-lesson.md).
- **On a Mac:** follow [the Mac guide](docs/setup-mac.md). Start here.
- **On a Windows PC with an NVIDIA card:** follow [the Windows guide](docs/setup-windows-wsl2.md), if the Mac is too slow.

## Commands

| Command | What it does |
| --- | --- |
| `uv run penguin benchmark` | Times your computer and estimates a full training run |
| `uv run penguin train --name first --start-from policies/walk-v3.pt` | Trains a little more, starting from the walk that works. Do this after a change |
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

> **Known gap:** the simulated servo gears are probably too easy to turn. With the gear inertia published for a similar small servo, walk-v3 falls in most trials and works its servos far beyond their limit. The numbers below are therefore too optimistic. The trial walk described next covers this.
>
> **Trial walk for stronger motors:** [policies/walk-hd1910.bin](policies/walk-hd1910.bin) uses the body from the 3D design and HD-1910 leg motors, with gear inertia and friction from published measurements. The motors are limited to 40% of their push, and the feet have the design's 1 mm rubber sole.
>
> Tested on the newest design (450 g), with fast head and flipper movement, a shaky balance estimate and floors from slippery to carpet, 138 of 140 simulated penguins stayed up for 15 seconds. The hardest-working motor reached 0.8 of its rating. It walks at 4.9 cm/s when asked for 8, so to walk at 5 cm/s, ask for 8. Don't do this backwards, because it falls more often there. While walking, the six leg motors draw about 1 W together, and up to about 2.3 W in the worst simulated penguin. That is calculated from the motor data, and leaves out the servos' electronics. It turns at about 26 of 29 degrees a second, and much more slowly on carpet.
>
> **Balance still matters.** In a longer test 14 of 400 fell, and 1 of 400 after correcting the balance. On a real penguin, that means moving the battery or adding a small weight until both feet carry the same load, and setting a small fixed ankle angle for front to back. Leaning the penguin sideways with its hips made things worse, so fix that side with weight. Repeat the test with `uv run python tools/balance_test.py policies/walk-hd1910.bin hd1910`.
>
> It is not final, because the body and motors may still change. To test it: `uv run penguin test policies/walk-hd1910.bin --experiment hd1910`.

> **Which floor and sole?** How far the penguin turns depends on how easily a foot spins on the spot (`floor_twist`). These are estimates from the sole's curve and the penguin's weight; nobody has measured them:
>
> | Sole and floor | `floor_twist`, metres | Turned in 10 s when asked for 286 degrees, by delay (previous walk; the current one is similar) |
> | --- | --- | --- |
> | Hard printed sole, sanded smooth, on a hard floor | 0.0002 | 320 to 360 |
> | Thin rubber sheet on the sole, hard floor | 0.001 to 0.002 | 280 to 330 |
> | Printed sole with a flat left by the first layer | 0.002 to 0.003 | 190 to 230 |
> | Our stickiest test | 0.005 | 100 to 140 |
> | Carpet | 0.005 to 0.009 | 60 to 90 at 0.007 |

It works in simulation. No real robot has used it yet. This is [policies/walk-v3.bin](policies/walk-v3.bin), from one full run of 90 million ticks with the settings in this folder. It was tested on 20 new penguins of different weight, grip, motor strength and reaction time:

| Asked for | Stayed up for 15 s | What it did | Hardest-working servo, average and worst penguin |
| --- | --- | --- | --- |
| Stand still | 20 of 20 | Stood still | 0.2, 0.4 |
| Forward, 8 cm/s | 20 of 20 | 8.1 cm/s | 1.2, 2.0 |
| Forward, 4 cm/s | 20 of 20 | 3.4 cm/s | 1.1, 2.0 |
| Backward, 5 cm/s | 20 of 20 | 4.9 cm/s | 1.1, 2.1 |
| Turn left or right, 29 degrees a second | 40 of 40 | 22 to 23 degrees a second, its weakest move | 1.0, 2.1 |
| Forward in a curve, 6 cm/s | 20 of 20 | 5.9 cm/s | 1.1, 2.0 |

In the last column, 1 is what the servo can keep up without overheating. Standing is well below it. Walking is around it, and well above it for penguins whose servos are much stiffer or slower to react than we expect. Measure a real servo before trusting this. `penguin test` lists these strained penguins as problems, and it should.

It also passes the 66 checks in the robot's own code ([sim_test.py](../../firmware/shared/test/sim_test.py)). A stricter check for real robots is met when commands reach the servos within 10 thousandths of a second, but not at 14 and 18, where the servos work too hard.

Older walks are kept for comparison: [walk-v2.bin](policies/walk-v2.bin) turns a little faster and takes slightly harder shoves, but is worse at going backward and on grippy floors. [walk-v1.bin](policies/walk-v1.bin) rocks while standing and falls at some delays.

**To improve next**, once a real servo has been measured: turning on a slippery floor. At the lowest grip we test, walk-v3 turns less than half as far as asked, and less still when commands arrive late.

Results vary from run to run, so always test your own.

What the simulation leaves out: play in the servo gears, uneven floors, and how the real servo behaves. Its stiffness and friction are guesses until one is measured.

## Credit

Pollen Robotics' [microduck_rl](https://github.com/pollen-robotics/microduck_rl) (Apache 2.0) showed which rewards and randomization work for a robot this small. The code here is our own. It uses [MuJoCo](https://mujoco.org), [MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) and [PyTorch](https://pytorch.org).
