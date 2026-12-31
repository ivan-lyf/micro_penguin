# How the penguin learns to walk

No experience needed. Each part points to the code, so you can read the idea first and then the real thing.

## The idea

Nobody writes down how to walk. Instead, a thousand simulated penguins try things, and a program scores what happens. Moves that led to more points become more likely. After tens of millions of tries, what is left is walking.

That is reinforcement learning, or RL. One round looks like this, 50 times a second:

1. The penguin **observes** its sensors.
2. The **policy** turns those numbers into an **action**.
3. The simulator moves everything forward by 20 ms.
4. The **reward** says how good that moment was.

## Observations: what it knows

The policy gets 29 numbers and nothing else: how it is tilting, how fast it is turning, its joint angles, what you asked for, and a clock. They are listed in [policy-interface.md](policy-interface.md).

The rule is that it may only use what the real penguin can measure. The simulator knows the exact walking speed, but the robot has no sensor for that, so the policy doesn't get it.

*Code: `obs()` in [env.py](../src/penguin_rl/env.py)*

## Actions: what it controls

The policy outputs six numbers from -1 to 1, one per leg joint. Each becomes a target angle, and the servo does the work of getting there. It doesn't control motor force directly, because the real servos accept angles.

*Code: `step()` in the same file*

## Policy: the part that decides

The policy is a small neural network: 6,470 adjustable numbers that turn 29 inputs into 6 outputs. At first they are random, and the penguin falls over in under a second. Training is the search for good values. The finished numbers are what gets copied to the robot.

*Code: `Actor` in [ppo.py](../src/penguin_rl/ppo.py)*

## Rewards: what you want

This is where you do most of the steering. The weights are in `[rewards]` in [penguin.toml](../penguin.toml). Some examples:

| Reward | Why it is there |
| --- | --- |
| `track_speed`, `track_turn` | Do what was asked |
| `stepping` | Lift the feet in turn. Without it, the penguin shuffles |
| `waddle_hint` | Rock from side to side with the clock. A hint, so it finds stepping sooner |
| `servo_heat` (penalty) | Don't overheat the motors, by pushing one way or by shaking |
| `restless_standing` (penalty) | Stand quietly, without constant small corrections |
| `action_change` (penalty) | Don't twitch |

RL gives you exactly what you score, not what you meant. In an early run here, the penguins found that standing almost still, with their legs pressed hard against each other, earned decent points for "speed". Later, charging too much for effort from the start made them afraid to try anything. The fix was to be stricter about speed, pay more for stepping, and let the penalties grow slowly during training (`gentle_start`).

A later mistake was harder to see. The first full walk looked fine but strained the servos up to four times too much while standing. The effort penalty averaged the push over a moment and then squared it, so pushing hard forward and then hard back counted as nothing. The penguin rocked to and fro, and it cost no points. Squaring first and averaging afterwards fixed the score, because a real motor heats up in either direction. When something looks wrong, check first whether your score can even see it.

*Code: `reward()` in env.py*

## PPO: how it improves

PPO is the learning method. It repeats three steps:

1. **Collect.** Every penguin acts for about half a second, with some randomness added so that it discovers new things.
2. **Judge.** A second network, the **critic**, predicts how many points to expect. If an action went better than predicted, it has a positive **advantage**.
3. **Learn.** Make actions with a positive advantage more likely, and the others less likely.

The P in PPO stands for "proximal", meaning nearby. The scores were collected by the current policy, so they say little about a very different one. PPO therefore only allows small changes per round.

The critic is thrown away after training. Only the policy goes on the robot.

The randomness in step 1 needs care too. It starts large, to discover, and shrinks near the end, to polish. The first walk had a bug here: the two hips that lean sideways stayed almost fully random for the whole run, so everything else had to be learned while being shaken.

*Code: `collect()` and `learn()` in ppo.py. The key line is `policy_loss`.*

One extra trick: a penguin is the same on both sides. Every experience is also learned from in a mirror, with left and right swapped, so it gets twice the practice.

## Domain randomization: surviving the real world

The simulation is wrong. We guessed the servo's stiffness, and the floor in your home is not the floor in the computer. A policy trained in one exact world learns that world's quirks and falls over in yours.

So every simulated penguin is different: heavier or lighter, on grippy or slippery floor, with weak or strong servos, slow reactions, crooked sensors and the occasional shove. A policy that works for all of them has a fair chance with the real one, which is just one more variation.

The ranges are in `[randomize]` in penguin.toml. Too narrow, and it fails on the robot. Too wide, and it learns to be timid.

*Code: `random_models()` in [model.py](../src/penguin_rl/model.py)*

## From simulation to the real penguin

1. **Rehearse.** `penguin test` runs the exported file on new penguins, using separate code and finer physics. A mistake in the export shows up here.
2. **Try different delays.** The time between sensing and moving matters a lot. The first walk stood quietly with no delay, rocked at 6 thousandths of a second and fell over at 10. [sim_test.py](../../../firmware/shared/test/sim_test.py) runs the robot's own code at five delays.
3. **Measure.** Weigh the finished penguin and time how a real servo moves. Put the numbers in penguin.toml and train again. The servo is the biggest guess in the simulation.
4. **Hold it up.** First run with the feet off the ground, then on the floor with a hand ready.
5. **Adjust.** If it does something the simulation didn't, find out what was wrong in the simulation, fix that, and train again.

## Your first experiment

What happens if you stop paying for lifting the feet? Guess first, then find out. You need a normal run called `first` ([Mac guide](setup-mac.md)). Then:

```sh
caffeinate -i uv run penguin train --experiment no-stepping --name no-stepping --steps 12e6
uv run penguin test runs/no-stepping/policy.bin
uv run penguin video runs/first/policy.bin runs/no-stepping/policy.bin
open runs/compare.mp4
```

The first command practises for 12 million ticks from nothing. In the video, the normal penguin is on the left.

<details>
<summary>What happened when we tried it</summary>

This was with an earlier version of the rewards, so yours may differ. It still walked and turned, and it did what it was asked at least as well. But it skimmed over the floor. Turning on the spot, its feet rose about 1 mm, against 3 to 4 mm for a normal penguin after the same practice, and about 10 mm after a full run.

On the simulator's perfectly flat floor, skimming costs nothing, so the penguin never learns that it is a bad idea. On a real floor, a rug edge would trip it. That is why we pay for lifting the feet: the reward has to say what the simulation can't show.

</details>

An experiment is a small file in [experiments/](../experiments/) that lists only what changes. Copy one, rename it, and change one thing at a time. Two more ideas: set `servo_heat = 0` and watch the hip load in `penguin test`, or set `floor_grip = [0.2, 1.1]` under `[randomize]`.

## Words you will meet elsewhere

Agent (the penguin), environment (the simulated world), episode (one attempt, up to 20 seconds), rollout (a batch of recorded experience).
