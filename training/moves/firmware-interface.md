# Proposal: running the moves policy on the robot

Nothing here has run on a robot. `policies/moves.bin` is trained with exactly these rules. Its header is marked 0, simulation only.

One extra network, `moves.bin`, handles getting up, rolling over, sitting down and rising. It runs instead of the walk, never at the same time, at the same 50 ticks a second.

## Network

39 inputs, two hidden layers of 128 and 64 with ELU, 8 outputs. About 14,000 numbers, 55 kB. Inputs are already scaled in the formulas below and then limited to -5 to 5.

| Inputs | What | Scaling |
| --- | --- | --- |
| 0 to 2 | Turning speed x, y, z from the motion sensor, rad/s | divide by 4 |
| 3 to 5 | Direction of gravity in body axes, length 1. Standing is (0, 0, -1) | none |
| 6 to 13 | Joint angles minus the standing pose, rad | divide by 0.8 |
| 14 to 21 | Joint speeds, rad/s | divide by 5 |
| 22 to 29 | The previous outputs, after limiting to -1 to 1 | none |
| 30 | Goal: 0 stand, 1 sit | none |
| 31 to 38 | The final motor targets sent last, after every limit below, minus the standing pose, rad. After the motors were off, use the measured angles | divide by 0.8 |

Joint order everywhere: left hip roll, left hip pitch, left ankle, right hip roll, right hip pitch, right ankle, left flipper, right flipper. The standing pose is 0 for all, except -5 degrees at the ankles. Signs for the legs are those of the walk. A positive flipper angle is forward and up. The head stays at 0.

## From outputs to motor targets

1. Limit each output to -1 to 1.
2. Positive outputs scale from the standing pose to the joint's upper limit, negative ones to its lower limit.
3. Keep the feet clear of the body: move only the ankle until hip pitch plus ankle is between **-68 and 50** degrees. The body itself allows about -74 to 55.
4. Keep the feet apart, as in the walk: both legs together lean inward at most 1 degree, corrected half on each side. This only touches hip roll, so steps 3 and 4 can swap.
5. Move 30% of the way from the last target to this one, and at most 0.20 rad per tick.

The walk's rule on foot tilt is not used here.

| Joint | Limits during these moves, degrees |
| --- | --- |
| Hip roll | -20 to 20 |
| Hip pitch | -75 to 30 |
| Ankle | -45 to 45 |
| Flippers | -100 to 180 |

## Motor settings

HD-1910 legs: position gain 24 as for the walk, and a drive limit of **40%**, not 50%. SCS0009 flippers: full drive. Their 280 degrees of travel need the horn mounted turned by 40 degrees, as in the 3D design.

Trained with 0 to 20 ms of delay and angle steps of 0.09 degrees (legs) and 0.29 degrees (flippers). In simulation, 95% of tries spend under 0.4 s in a row pushing hard without moving, and none over 1 s.

## When it runs

| State | Enters when | Leaves when |
| --- | --- | --- |
| Walk | The moves have held a stand for 0.5 s: upright within 15 degrees, turning slower than 1 rad/s | Asked to sit, or tilted past 50 degrees |
| Fallen | Tilted past 50 degrees. Motors off | Lying still for 1 s, then moves with goal 0 |
| Moves, goal 0 | From fallen, or asked to rise | Standing held for 0.5 s with the legs within 0.35 rad of the standing pose, then the walk with speed 0 and its previous outputs at 0 |
| Moves, goal 1 | Asked to sit, while standing still | Asked to rise. Motors go limp after 2 s seated |
| Give up | 3 tries of 8 s without standing | Motors off, ask for help out loud |

The 50 degree motor cut-off has to become the *Fallen* state. Keep a real cut-off for picking the robot up, low battery, overheating and lost servo replies.
