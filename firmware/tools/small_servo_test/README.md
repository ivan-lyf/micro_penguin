# Test one small servo: strength and horn size

The flippers push the penguin up from its back, using one Feetech SCS0009 each. In simulation this works in about 9 of 10 falls, and more often with a stronger servo. One of our two simulations gets there with two thirds of the label strength, the other was run at full strength, so the real number matters. Nobody we know of has published a measured strength. This test takes about 30 minutes.

**This guide has not been tried on real hardware.** The program builds for the chip and passed a run against a pretend servo.

## What you need

- One SCS0009 (SC-0090-C001) **with horns**. Some listings leave the horns out, so ask first.
- Everything from the [leg servo test](../servo_test/README.md). Buying both servos together saves a second delivery.

## Steps

1. **Measure the horns.** For each one: total length and width, plate thickness, height and width of the round hub, and size and spacing of the small holes, in millimetres. Three printed adapters are made to fit one of them.
2. **Find ground and connect the servo** as in steps 2 and 3 of the leg servo test. This servo's own plug takes jumper wires, so don't cut its cable. Here too the middle wire is power. It allows **7.4 V at most**, so use the four AA cells.
3. **Load `small_servo_test.ino`** from this folder. The leg servo's program doesn't work with this servo.
4. Type `scan`. It should answer with its number, voltage, temperature and gain. Switch off, swap the 47 ohm resistor for a plain wire, and switch on again.
5. Type `scan`, then `swing`. It should turn smoothly both ways.
6. **Measure the strength.** Screw on the longest horn and fix the stick to it. Clamp the servo so the stick rests level on the kitchen scale, touching it exactly **3 cm** from the shaft. Set the scale to zero.
7. Type `press` and read the scale while it presses. If the arm lifts instead, type `flip` and try again. Do this **five times, one minute apart**, so the servo can cool. Write the grams beside each RESULT line.

## What the numbers mean

Grams times 3, divided by 1000, gives kg·cm. The battery sags while pressing, so correct for it: multiply by 6 and divide by the voltage in the RESULT line. This assumes that strength follows voltage.

| Strength at 6 V | At 3 cm and 6 V, the scale shows | Meaning |
| --- | --- | --- |
| 2.3 kg·cm or more | 770 g or more | As good as its label. Keep it for the flippers |
| 1.6 to 2.3 kg·cm | 530 to 770 g | Weaker than its label. Simulate getting up again with the real number |
| Below 1.6 kg·cm | under 530 g | Use a stronger flipper servo |

If the five results drop steadily, the servo is heating up. Use the first two, and report the drop.
