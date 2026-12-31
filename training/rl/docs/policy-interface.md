# What goes into and out of the walking policy

The simulation and the firmware must agree on this exactly. A swapped sign here makes a trained penguin fall over. The file layout itself is described with the firmware, in `firmware/shared/policy-format.md`; this page is the training side.

The policy runs 50 times a second. Sensors are read at the start of each 20 ms tick and motor targets go out in the same tick. Training adds up to 20 ms of extra delay.

**Directions:** x points forward, y to the penguin's left, z up. Turning left is positive.

**Joint order:** left hip roll, left hip pitch, left ankle, right hip roll, right hip pitch, right ankle. Roll turns around x and pitch around y, by the right-hand rule. So a positive hip pitch swings the foot backwards, and a positive hip roll moves either foot towards the penguin's left.

## In: 29 numbers

| Position | What | Unit |
| --- | --- | --- |
| 0 to 2 | Turning speed from the gyro, x y z | rad/s |
| 3 to 5 | Which way is down, seen from the body. Upright is 0, 0, -1 | none |
| 6 | Requested forward speed | m/s |
| 7 | Requested turning speed | rad/s |
| 8 | Walk flag: 1 walking, 0 standing | none |
| 9 to 14 | Joint angle minus the default pose | rad |
| 15 to 20 | Joint speed: change in reported angle over one tick | rad/s |
| 21 to 26 | The policy's previous output, after clipping | none |
| 27, 28 | Sine and cosine of the gait clock | none |

The gait clock moves on by `gait_hz` × 0.02 each walking tick, after the inputs are built. It is held at zero while standing, so the first walking tick sees 0 and 1. The left foot should be in the air during the first half of the clock.

## Out: 6 numbers

1. Clip each to between -1 and 1. This is the "previous output" for the next tick.
2. Target angle = default pose + action scale × output.
3. Clamp each joint: hip roll ±20°, hip pitch ±30°, ankle ±30°.
4. Keep the feet apart. If right hip roll − left hip roll is more than 1°, take the excess, add half to the left and subtract half from the right.
5. Keep each foot clear of the body. If hip pitch + ankle is outside ±30°, move only the ankle until the sum is back at the limit.
6. Move each joint at most 0.20 rad from the last target sent.

The order matters. Steps 4 and 5 can't push a joint past its limit from step 3, and step 6 can't break the rules as long as the last target obeyed them.

| Step 3 gives (degrees, joint order) | Step 5 gives | Why |
| --- | --- | --- |
| 5, 0, -3, 5, 0, -3 | 5, 0, -3, 5, 0, -3 | Leaning both legs the same way is fine |
| -10, 0, 0, 10, 0, 0 | -0.5, 0, 0, 0.5, 0, 0 | Both feet inward: 19° too much, shared |
| 0, 25, 20, 0, -30, -10 | 0, 25, 5, 0, -30, 0 | 15° over on the left, 10° under on the right |

The head and flippers are not controlled by the policy. In training they wave about at random.

## Size

Two hidden layers of 64 with ELU: 6,470 numbers, 26 kB. That is about 6,300 multiplications per tick, or 0.3 million a second.
