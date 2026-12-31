# Getting up, sitting down and the backflip

A small neural network that gets the penguin up after a fall, sits it down and helps it rise again. **It only exists in simulation. Nothing here has run on a real robot.**

## What it can do

[Watch the film](moves-v2.mp4): walking, sitting, rising and three falls in one take, then the backflip clips.

| Move | Worked, out of 200 different simulated penguins | Usual time |
| --- | --- | --- |
| Up from face down | 100% | 1.1 s |
| Up from its back | 90% | 2.7 s |
| Up from its left / right side | 94% / 94% | 2 s |
| Up from any random position | 93% | 1.7 s |
| Sit down | 100% | 0.5 s |
| Rise from sitting | 99% | 1.0 s |

This test left out one thing the robot does: it lets go of a flipper that pushes hard for a second. With that, one try gets up from the back 80% of the time and from the sides 85 to 88%. These are single tries of 8 seconds. Without that rule, three tries bring its back to 95%, its left side to 97% and any random position to 98%.

Every penguin has its own weight, balance, grip, motor strength, gear inertia, delay and sensor errors. The body is the 450 g one from the 3D design. The legs are HD-1910 servos held to 40% of their torque. The flippers are the small SCS0009, counted at two thirds of their label. After sitting down, it stays seated with the motors off (100 of 100).

We checked it on two versions of the simulator, MuJoCo 3.11.0 and 4.2.0. The numbers agree to within 5 points.

### With the robot's own code

The table above is our own test. A stricter one runs the code that goes on the robot: the penguin is shoved over while walking, gets up in at most three tries, and has to walk on.

| Shoved or lying | Worked |
| --- | --- |
| Forwards | 190 of 200 |
| Left / right | 180 of 199 / 193 of 200 |
| Backwards | 437 of 500 (87%) |
| Lying in any position | 185 of 200 |
| Sit, rest, rise and walk | 188 of 200 |

**Falling on its back is the weak spot, and motor strength decides it.** With motors at 95% of the planned strength or more, 97% get up from the back. Below that, 71% do. The robot also lets go of a flipper that pushes hard for a second, to protect the servo. If effort that goes into moving didn't count, 90% would get up instead of 87%. Flippers a quarter stronger would add about 6 points.

What didn't help: more training on weak motors, a ridge on the back, legs at 50% push, and flippers of 80 mm. Flippers of 63 mm are much worse from the sides.

How it gets up: it rolls onto its belly, pushes itself up with its flippers like arms, folds its legs underneath and straightens. Rising from sitting works the same way.

## What the body needed

| | Before | Now |
| --- | --- | --- |
| Flippers, shoulder to tip | 50 mm | 70 mm |
| Hip, foot forward | 50 degrees | 75 degrees |
| Ankle, each way | 35 degrees | 45 degrees |
| Toes folding up towards the belly | about 40 degrees | 70 degrees, thanks to two hollows in the belly |
| Knees, stronger motors | none | none needed |

## The backflip

**Not possible with these motors.** In the best jump we found, the penguin turns about 85 to 95 of the 360 degrees before its body hits the floor, which is little more than falling over. Full power and battery voltage don't help. The motors turn too slowly for legs this short, and their own gears are hard to spin up.

With an imaginary motor, 4 times as fast, twice as strong and with a tenth of the gear inertia, it turns all the way round and lands on its feet. That is 8 times the power. At 3 times the speed it still fails. We found no such motor in this size.

## Try it

Set up [../rl](../rl/README.md) first, then run these from this folder with the same Python:

```
python policy.py test policies/moves-v2.pt          # count how often each move works
python policy.py tries policies/moves-v2.pt         # allow three tries, with the motors off in between
python policy.py limp policies/moves-v2.pt          # switch the motors off while seated, then rise
python policy.py export policies/moves-v2.pt policies/moves.bin   # the file the robot reads
python video.py policies/moves-v2.pt film.mp4       # film everything in one take
python flip.py air 60 6 0.5 1 1 1                   # look for the best jump with the planned motors
```

To train it again, collect worked examples, then let the policy copy and practise them:

```
python examples.py up 0 100
python examples.py roll 2 100
python examples.py sitroll 3 60
python examples.py sit 4 35
python policy.py train mine --imitate --minutes 60
```

`policy.py test` now also lets go of a flipper that pushes hard for a second, as the robot does, so it shows lower numbers than the first table.

## Files

| File | What it does |
| --- | --- |
| `robot.py` | The simulated penguin: body from the 3D design, motors, and how penguins differ |
| `search.py` | Finds a move as a short list of poses, by trying hundreds and keeping the best |
| `examples.py` | Uses the search to collect worked examples on different penguins |
| `policy.py` | Trains the network, first by copying the examples, then by practice, and tests it |
| `back.py` | Tests getting up on the same 400 penguins, with other flipper lengths and strengths |
| `flip.py` | Looks for the best backflip a given motor allows |
| `train.py` | Fixed pose sequences without a network. Good for sitting, not for getting up |
| `feasible.py` | Checks whether each penguin could get up at all |
| `video.py` | Makes the film |
| `seeds/` | One worked solution for each move |
| [firmware-interface.md](firmware-interface.md) | How the robot's software would run the network |

## What we don't know yet

- How strong the SCS0009 really is, and the HD-1910's exact speed, friction and gear inertia. We used published measurements of the HD-1910 and varied them widely.
- How hard the landings are. The simulated parts are perfectly stiff.
- Whether the flippers and shoulders survive repeated push-ups.
