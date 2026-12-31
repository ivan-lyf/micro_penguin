# The policy file

`policy.bin` carries a trained walk from the training computer to the body chip. What the 29 inputs and 6 outputs mean is described in [the training guide](../../training/rl/docs/policy-interface.md). This page covers only the layout.

All numbers are stored low byte first. `f32` is a 4-byte decimal number, `u16` a 2-byte whole number.

| Part | Type | Meaning |
| --- | --- | --- |
| Marker | 4 bytes | `PGPL` |
| Header | 6 × u16 | Version (1), inputs (29), outputs (6), number of layers (1 to 4), activation (0 tanh, 1 ELU, 2 ReLU), mark (0 simulation only, 1 cleared for a real robot) |
| Gait frequency | f32 | Waddles per second, 0 to 5 |
| Action scale | 6 × f32 | Radians for an output of 1 |
| Default pose | 6 × f32 | Standing angles in radians |
| Mean, then spread | 29 × f32 each | Each input becomes (input − mean) / spread, clipped to ±5 |
| Each layer | u16, u16, f32s | Inputs, outputs (up to 256), weights one output at a time, then biases |
| Worked example | 29 + 6 × f32 | One set of inputs and the clipped outputs they must give |
| Checksum | u32 | CRC-32 of everything before it, the same as Python's `zlib.crc32` |

The activation is applied after every layer except the last. The last layer's output is clipped to ±1.

**The mark:** training always writes 0. The body chip refuses to use such a file and falls back to the built-in gait. Mark a walk as cleared only after `sim_test.py` says it is fit, with `python firmware/tools/policy_file.py clear policy.bin`.

When it starts, the body chip checks the checksum and works through the example. If its answer differs by more than 0.001, it refuses the file and uses the built-in gait.

The file does not carry the joint limits. After the policy has answered, the chip does this, in this order. Training does the same.

1. Limit hip roll to ±20°, and hip pitch and ankle to ±30°.
2. If hip pitch plus ankle is beyond ±30°, change the ankle until the sum is exactly 30°. Otherwise the foot can hit the body.
3. If right hip roll minus left hip roll is over 1°, take half of the extra off each leg. Otherwise the feet touch.
4. Move each joint at most 0.20 rad from its last target.

## The second file, for getting up and sitting

`moves.bin` has the same layout with 39 inputs and 8 outputs: the six legs, then the left and right flipper. The gait frequency and action scale are not used. Write 0 and 1.

The inputs are plain units, and the file's mean and spread do the scaling. In order: gyro in rad/s (3), direction of gravity (3), joint angles minus the default pose (8), joint speeds in rad/s (8), the previous outputs (8), the goal (0 stand, 1 sit), and the last targets minus the default pose (8). With mean 0, the scaling in [the training guide](../../training/moves/firmware-interface.md) means a spread of 4, 1, 0.8, 5, 1, 1 and 0.8.

After the network has answered, the chip does this, in this order. Training must do the same.

1. An output of 1 is the joint's upper limit, -1 the lower one and 0 the default pose.
2. If hip pitch plus ankle is below -35° or above 50°, change the ankle until it isn't.
3. The same rule for the hip rolls as above.
4. Move 30% of the way from the last target, and at most 0.20 rad.

The numbers for both are in [penguin_config.h](include/penguin_config.h).

`training/rl` writes this file. To check one without the robot:

```bash
python firmware/tools/policy_file.py check policy.bin
```
