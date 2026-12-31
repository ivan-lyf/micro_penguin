# Test one servo before buying nine

One Feetech SCS0009 answers six questions that no web page could. Allow two to three hours.

| Question | Why it matters |
| --- | --- |
| Which end of the plug is ground? | Connecting it backwards could damage the board |
| How big is the horn? | Nine printed adapters are made to fit it |
| Does it overheat? | The hips work close to the servo's limit |
| How stiff is it? | The walking simulation uses a guess of 4 N·m per radian |
| Can it be made softer or stiffer? | A better setting may stop the rocking without new parts |
| How late does it react? | Stiffness and delay together can make the penguin rock |

**This guide has not been tried on real hardware.** The program builds for the chip and passed a run against a pretend servo.

## What you need

**No soldering is needed**, as long as the XIAO comes with its pins already soldered on.

| Buy | Use | Reused in the penguin? |
| --- | --- | --- |
| 1 SCS0009 (SC-0090-C001), **with horns and screws** | The servo to test. Ask the shop to confirm the horns, because some listings leave them out | Yes |
| 1 Seeed XIAO ESP32S3, the **pre-soldered** version | Runs the test | Yes |
| Holder with switch for 4 AA cells, and 4 new **alkaline** cells (about 6 V) | Powers the servo | No |
| Small breadboard and 10 male-to-male jumper wires | Connects it all. The jumper pins also push into the servo's plug | No |
| 2 crocodile clip leads | Join the battery holder's loose wires to jumper wires | No |
| Resistors: 47 ohm, 1k, 4.7k, one of each (a mixed pack is easiest) | Protect the servo and the XIAO | No |
| Multimeter with **diode mode** and a **continuity beeper** | Finds the ground wire. Needed again for the circuit board | Tool |

| From around the house | Use |
| --- | --- |
| USB-C cable that carries data, not only charging | Connects the XIAO to the computer |
| Small Phillips screwdriver, size PH0 or PH00 | The horn screw |
| Kitchen scale | Weighing the bag |
| Ruler, or better, calipers | Measuring the horns |
| Stiff stick about 7 cm long, small bag, string, tape, clamp | Arm and weight |

Don't use the penguin's battery. It gives up to 8.7 V, and the servo allows 7.4 V.

## 1. Measure the horn and the plug

Do this before connecting anything.

1. Photograph the plug from both flat sides, with the wire colours showing.
2. For each horn, measure the total length and width, the plate thickness, the height and width of the round hub, and the size and spacing of the small holes. Use millimetres.
3. Press one horn on the shaft. It should click over the teeth and not slip.

## 2. Find the ground wire

The middle wire is power. The datasheet says ground is on one side of it and signal on the other.

1. Set the multimeter to diode mode (the arrow symbol).
2. Touch **red** to one outer contact and **black** to the other. Write down the number, then swap the probes.
3. The lower number, often 0.4 to 0.7, should appear when **red is on ground**.

This is a strong hint, not proof. Compare it with your photo, and ask for a second opinion if the two readings are similar.

## 3. Connect it

Keep the battery holder switched off. With the multimeter on volts, first check the holder: about 6 to 6.6 V, and which wire is "+".

| From | To |
| --- | --- |
| Battery + | **47 ohm resistor**, then the servo's middle wire |
| Battery - | Servo ground, **and** XIAO GND |
| XIAO D8 | 1k resistor, then servo signal |
| XIAO D9 | 4.7k resistor, then servo signal |

Don't connect the battery to any pin of the XIAO except GND. USB powers the XIAO.

## 4. Load the program

1. Install the [Arduino IDE](https://www.arduino.cc/en/software). In Boards Manager, install **esp32 by Espressif Systems**.
2. Open `servo_test.ino`. Choose the board **XIAO_ESP32S3** and its port, then press Upload.
3. Open the Serial Monitor. Set it to 115200 and **New Line**.

## 5. First contact

1. Switch the battery on and type `scan`.
2. It should answer with a number (usually 1), a voltage, a temperature, and its **gain** and damping. Write the gain down: this is the factory setting.
3. If it doesn't, switch off at once and feel the servo. If it is warm, stop and ask. If it is cold, check the wires and your answer in step 2.
4. When it answers, switch off and **replace the 47 ohm resistor with a plain wire**. The resistor only protects the first try.
5. Switch on, type `scan`, then `swing`. The servo should turn about 29 degrees each way, smoothly and without grinding.

## 6. Measure the delay

With no arm fitted, type `delay`. Copy the line that starts with RESULT.

## 7. Measure the stiffness

1. Clamp the servo to a table edge, with the shaft sideways.
2. Screw a horn on, and tape or screw the stick to it so it points **level**, out over the edge.
3. Mark the stick exactly **5 cm from the centre of the shaft**.
4. Fill the bag until it weighs **150 g** with its string.
5. Type `stiff 150 5` and follow the instructions.
6. Repeat three times and copy each RESULT line. One reading step is 0.3 degrees and the arm only sags about 1 degree, so the results will vary. Use the middle one.

## 8. Try other gains

The gain sets how hard the servo pushes back when it is off target. Lower is softer. Keep the same arm and weight, and take the weight off before each change.

1. Work out four gains: a quarter, a half and three quarters of the factory gain, and the factory gain itself.
2. Type `gain` and the first number, for example `gain 8`.
3. Type `stiff 150 5` and copy the RESULT line. Then take the arm off, type `delay`, and copy that too.
4. Repeat for the other gains. If the servo buzzes or shakes, type `x` or switch the battery off, and write that down.

**Check that the servo forgets the change.** This is expected, but nobody has tested it on this servo.

1. Set the gain to half the factory number.
2. Switch the battery off, wait 10 seconds, switch it on, and type `scan`.
3. It should show the factory gain again. If it shows your number, the change was stored: type `gain` with the factory number, repeat the check, and report it.

Leave the servo at its factory gain for the next step.

## 9. Measure the heat

This load is about what the datasheet says the servo can hold for a long time.

1. Keep the same setup. Hang the bag **just above the table or floor**, because the motor lets go if it gets hot.
2. Type `heat 10` and follow the instructions. Stay beside it. Press Enter to stop early.
3. Copy the whole table. The program switches the motor off at 62 °C.

| Result after 10 minutes | Meaning |
| --- | --- |
| Below 50 °C and hardly rising | Good sign for keeping this servo |
| 50 to 61 °C, or still rising | Borderline. Expect short walks with rests |
| Reached 62 °C | Don't order nine. The hips need a stronger servo or a lighter robot |

These limits are our own judgement. Inside the penguin there is less air, and walking is not the same as holding still.

## 10. Write it down

| Measurement | Result |
| --- | --- |
| Wire colours, from the ground side | |
| Horn: length, width, plate thickness, hub width, hub height, holes | |
| Delay: starts moving, 63% of the way | |
| Stiffness, three tries | |
| Friction, three tries | |
| Factory gain and damping | |
| Stiffness and delay at each of the four gains | |
| Does it forget a new gain when switched off? | |
| Temperature at the start and after 10 minutes | |
| Lead length | |

Where each result goes: the gain into `kLegGain` in [penguin_config.h](../../shared/include/penguin_config.h), but only once training has picked a value. Stiffness, friction and delay into [penguin.toml](../../../training/rl/penguin.toml), horn size into the [body design](../../../mechanical/cad/README.md), and the plug direction into the [board guide](../../../hardware/pcb/README.md).
