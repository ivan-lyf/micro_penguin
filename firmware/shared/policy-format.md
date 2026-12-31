# The policy file

`policy.bin` carries a trained walk from the training computer to the body chip. What the 29 inputs and 6 outputs mean is described in [the training guide](../../training/rl/docs/policy-interface.md). This page covers only the layout.

All numbers are stored low byte first. `f32` is a 4-byte decimal number, `u16` a 2-byte whole number.

| Part | Type | Meaning |
| --- | --- | --- |
| Marker | 4 bytes | `PGPL` |
| Header | 6 × u16 | Version (1), inputs (29), outputs (6), number of layers (1 to 4), activation (0 tanh, 1 ELU, 2 ReLU), 0 |
| Gait frequency | f32 | Waddles per second, 0 to 5 |
| Action scale | 6 × f32 | Radians for an output of 1 |
| Default pose | 6 × f32 | Standing angles in radians |
| Mean, then spread | 29 × f32 each | Each input becomes (input − mean) / spread, clipped to ±5 |
| Each layer | u16, u16, f32s | Inputs, outputs (up to 256), weights one output at a time, then biases |
| Worked example | 29 + 6 × f32 | One set of inputs and the clipped outputs they must give |
| Checksum | u32 | CRC-32 of everything before it, the same as Python's `zlib.crc32` |

The activation is applied after every layer except the last. The last layer's output is clipped to ±1.

When it starts, the body chip checks the checksum and works through the example. If its answer differs by more than 0.001, it refuses the file and uses the built-in gait.

The file does not carry the joint limits. After the policy has answered, the chip limits hip roll to 20° and hip pitch and ankles to 30°, set in [penguin_config.h](include/penguin_config.h). The ankle figure is not confirmed yet.

`training/rl` writes this file. To check one without the robot:

```bash
python firmware/tools/policy_file.py check policy.bin
```
