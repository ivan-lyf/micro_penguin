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

The numbers are in [penguin_config.h](include/penguin_config.h).

`training/rl` writes this file. To check one without the robot:

```bash
python firmware/tools/policy_file.py check policy.bin
```
