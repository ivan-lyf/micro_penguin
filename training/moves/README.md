# Getting up, sitting down and the backflip

A small neural network that gets the penguin up after a fall, sits it down and helps it rise again. **It only exists in simulation. Nothing here has run on a real robot.**

## What it can do

[Watch the film](moves-v1.mp4): walking, sitting, rising and three falls in one take, then the backflip clips.

| Move | Worked, out of 100 different simulated penguins | Usual time |
| --- | --- | --- |
| Up from face down | 99 | 1.4 s |
| Up from its back | 96 | 2.7 s |
| Up from its left / right side | 98 / 96 | 2.2 s |
| Up from any random position | 93 | 2.0 s |
| Sit down | 99 | 0.5 s |
| Rise from sitting | 100 | 0.9 s |

It lies, sits or stands in a random spot, with random weight, grip, motor strength, gear inertia and sensor errors, and has 8 seconds. The legs are HD-1910 servos held to 40% of their torque. The flippers are the small SCS0009, counted at two thirds of their label.

How it gets up: it rolls onto its belly, pushes itself up with its flippers like arms, folds its legs underneath and straightens. Rising from sitting works the same way.

## What the body needed

| | Before | Now |
| --- | --- | --- |
| Flippers, shoulder to tip | 50 mm | 70 mm |
| Hip, foot forward | 50 degrees | 75 degrees |
| Ankle, each way | 35 degrees | 45 degrees |
| Knees, stronger motors | none | none needed |

## The backflip

**Not possible with these motors.** In the best jump we found, the penguin turns 75 to 95 degrees before its body hits the floor, which is little more than falling over. Full power and battery voltage don't help. The motors turn too slowly for legs this short, and their own gears are hard to spin up.

With an imaginary motor, 4 times as fast, twice as strong and with a tenth of the gear inertia, it turns all the way round and lands on its feet. That is 8 times the power. We found no such motor in this size.

## Try it

Set up [../rl](../rl/README.md) first, then run these from this folder with the same Python:

```
python policy.py test policies/moves-v1.pt          # count how often each move works
python video.py policies/moves-v1.pt film.mp4       # film everything in one take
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

## Files

| File | What it does |
| --- | --- |
| `robot.py` | The simulated penguin: body from the 3D design, motors, and how penguins differ |
| `search.py` | Finds a move as a short list of poses, by trying hundreds and keeping the best |
| `examples.py` | Uses the search to collect worked examples on different penguins |
| `policy.py` | Trains the network, first by copying the examples, then by practice, and tests it |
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
