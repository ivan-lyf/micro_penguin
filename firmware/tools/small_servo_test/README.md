# Test one small servo: strength, self-protection and horn size

The flippers push the penguin up from its back, using one Feetech SCS0009 each. In simulation this works 97% of the time if the motors are at least as strong as we assumed, and 71% if they are weaker. For this servo we assumed about 1.5 kg·cm at the shaft, two thirds of its label. Nobody we know of has published a measured strength. This test takes about an hour.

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
7. Type `press` and read the scale while it presses, for a second and a half. If the arm lifts instead, type `flip` and try again. Do this **five times, one minute apart**, so the servo can cool. Write the grams beside each RESULT line.

## When does it protect itself?

Similar servos cut their own strength when they push too hard for too long. The [maker's settings table for this family](https://docs.waveshare.com/Memory_Map_Explanation/SC_Servo_Memory_Map_Explanation) gives 80% drive for 2 seconds, then a drop to 20%. The penguin's software lets a flipper push for 1.5 seconds, so we need to know that this is true.

**To protect the servo:** wait two minutes between runs and feel its case. If it is too hot to hold, let it cool fully. The program never presses for more than 3 seconds, and stops at 62 °C. Pressing at full strength is hard on the gears, so don't repeat a test more than the steps say. A servo that has been through this is better kept as the spare.

8. Type `settings`. It only reads, and doesn't change anything. It should show the drive limit, the time and the lower strength.
9. Set up the scale as in step 6. Type `protect`, and copy the RESULT line and the average drive. The scale should drop at the moment of the cut.
10. Type `protect 1`. This repeats the command 50 times a second, as the penguin does, in case a new command restarts the count.
11. **Find the limit.** Type `protect 0 5`, which presses less hard. Look at the average drive. Try other numbers from 1 to 40 until one run at a drive just under the limit doesn't cut and one just over it does. Four runs are enough.
12. **Does a pause restart the count?** Type `dip 100`. It presses for 1.5 seconds, lets go for a tenth of a second and presses again. Then try `dip 300`. If the servo already cuts during the first press, the pause can't be tested this way.
13. **Does it count while moving?** Take the servo off the scale and clamp it at a table edge. Fix a round jar lid, about 4 cm across, to the round horn. Tape a string to its rim, long enough to reach a cushion on the floor, and tie on a water bottle of about 600 g. Keep feet away.
    - Type `lift`. The servo first turns to its start position. Then stand the bottle on the cushion with the string just tight, and press Enter. It winds the string up slowly for 3 seconds, then lowers the bottle again.
    - If the string unwinds instead, type `flip` and start again.
    - Look at the average drive. It must be above the limit from step 11 for the result to count. If it is lower, add water, 100 g at a time, up to 900 g. If the servo stops turning, use less.

| Result | What to do in the software |
| --- | --- |
| Cuts after 1.8 s or later | Keep the 1.5 second limit |
| Cuts sooner | Lower `kMovePushTicks` in [penguin_config.h](../../shared/include/penguin_config.h). One tick is 0.02 s. Stay 0.3 s below the measured time |
| A pause doesn't restart the count | The software must add up pushes instead of starting from zero |
| No cut while moving | Only a blocked flipper needs the limit |

Copy all RESULT lines and average drives. The program's lines marked "ms" show how the drive changed over time.

## What the numbers mean

Grams times 3, divided by 1000, gives kg·cm. The battery sags while pressing, so correct for it: multiply by 6 and divide by the voltage in the RESULT line. This assumes that strength follows voltage.

| Strength at 6 V | At 3 cm and 6 V, the scale shows | Meaning |
| --- | --- | --- |
| 1.5 kg·cm or more | 500 g or more | As strong as the simulation assumed, or stronger. Keep it for the flippers |
| 1.2 to 1.5 kg·cm | 400 to 500 g | Weaker than assumed. Simulate getting up again with the real number |
| Below 1.2 kg·cm | under 400 g | Plan on a stronger flipper servo |

The label says 2.3 kg·cm, which would show about 770 g.

If the five results drop steadily, the servo is heating up. Use the first two, and report the drop.
