# Test one leg servo before buying the rest

The Feetech HD-1910-C001 is the proposed leg servo. The head and flippers would keep the smaller SCS0009. Testing one HD-1910 answers eight questions that no web page could. Allow two to three hours.

| Question | Why it matters |
| --- | --- |
| Which wire is ground? | Power connected backwards destroys this servo |
| What is in the box, and how big are the output discs? | The printed legs screw onto them |
| How stiff is it, and at which setting? | The simulated walk works best near 4 N·m per radian. A stiffer servo works harder |
| How late does it react? | Stiffness and delay together can make the penguin rock |
| How heavy do its gears feel? | In simulation, heavier gears make the penguin fall unless it trains for them |
| Does the torque limit reduce the current? | The board can supply 3 A per leg, less than three stalled servos want |
| Does it overheat? | The load used here is above the average walking load in simulation |
| Does it answer the way we expect? | The program relies on other builders' notes, not an official table |

**This guide has not been tried on real hardware.** The program builds for the chip and passed a run against a pretend servo.

## What you need

**No soldering is needed**, as long as the XIAO comes with its pins already soldered on.

| Buy | Use | Reused in the penguin? |
| --- | --- | --- |
| 1 Feetech HD-1910-C001 | The servo to test. Ask the shop if **both output discs, their screws and a cable** are included | Yes |
| 1 Seeed XIAO ESP32S3, the **pre-soldered** version | Runs the test | Yes |
| Holder with switch for 4 AA cells, and 4 new **alkaline** cells (about 6 V) | Powers the servo | No |
| Small breadboard and 10 male-to-male jumper wires | Connects it all | No |
| 5 crocodile clip leads (usually sold as a pack of 10) | Join the servo's and battery's bare wires to jumper wires | No |
| Resistors: 47 ohm, 1k, 4.7k, one of each (a mixed pack is easiest) | Protect the servo and the XIAO | No |
| Multimeter with **diode mode**, a **continuity beeper** and a **10 A current range** | Finds the ground wire and measures current. Needed again for the circuit board | Tool |

| From around the house | Use |
| --- | --- |
| USB-C cable that carries data, not only charging | Connects the XIAO to the computer |
| Small Phillips screwdriver, size PH0 or PH00 | The disc screws |
| Scissors or wire strippers | Baring the ends of the servo's wires |
| Kitchen scale that reads up to 3 kg or more | Weighing the bag, and measuring how hard the servo pushes |
| Ruler, or better, calipers | Measuring the discs |
| Light, stiff stick about 12 cm long, small bag, string, tape, clamp | Arm, weight and stop |

Don't use the penguin's battery. A fully charged one can go above the servo's 8.4 V limit.

## 1. Measure the discs and the plug

Do this before connecting anything.

1. Photograph everything in the box, and the plug from both flat sides with the wire colours showing.
2. For each output disc, measure the width, how far it sticks out, and the size and spacing of its holes. Use millimetres. The maker's 3D file suggests a 16 mm disc on both sides.
3. Measure the servo's body and the length of its cable.
4. Cut the plug off **one** end of the cable, so the other end still fits the servo. Bare about 8 mm of each of the three wires and keep them apart.

## 2. Find the ground wire

The middle wire is power. One outer wire is signal and the other is ground. **Never put battery + on an outer wire.** Plug the cable into the servo, and leave everything else disconnected.

1. Set the multimeter to diode mode (the arrow symbol).
2. Touch **red** to one outer wire and **black** to the other. Write down the number, then swap the probes.
3. The lower number, often 0.4 to 0.7, should appear when **red is on ground**.

This is a strong hint, not proof. Compare it with your photo, and ask for a second opinion if the two readings are similar.

## 3. Connect it

Keep the battery holder switched off. With the multimeter on volts, first check the holder: about 6 to 6.6 V, and which wire is "+".

| From | To |
| --- | --- |
| Battery + | **47 ohm resistor**, then the servo's middle wire, using a clip lead |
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
2. It should answer with a number (usually 1), a voltage, a temperature, a torque limit, and its **gain** and damping. Write them down: these are the factory settings. Other builders report gain 32 and damping 40.
3. If it reports unexpected settings, switch off and stop there. The notes we relied on are wrong for your servo.
4. If it doesn't answer, switch off at once and feel the servo. If it is warm, stop and ask. If it is cold, check the wires and your answer in step 2.
5. When it answers, switch off and **replace the 47 ohm resistor with a plain wire**. The resistor only protects the first try.
6. Switch on, type `scan`, then `swing`. The servo should turn about 29 degrees each way, smoothly and without grinding. From here on, the program holds the torque limit at half.

## 6. Measure the delay

With no arm fitted, type `delay`. Copy the line that starts with RESULT.

## 7. Measure the stiffness

1. Clamp the servo to a table edge, with the shaft sideways.
2. Tape or screw the stick to the output disc so it points **level**, out over the edge.
3. Mark the stick exactly **5 cm from the centre of the shaft**.
4. Fill the bag until it weighs **300 g** with its string.
5. Type `stiff 300 5` and follow the instructions.
6. Repeat three times and copy each RESULT line. The arm should sag a degree or two. Use the middle result.

## 8. Try other gains

The gain sets how hard the servo pushes back when it is off target. Lower is softer. Keep the same arm and weight, and take the weight off before each change.

1. Work out four gains: a quarter, a half and three quarters of the factory gain, and the factory gain itself.
2. Type `gain` and the first number, for example `gain 8`.
3. Type `stiff 300 5` and copy the RESULT line. Then take the arm off, type `delay`, and copy that too.
4. Repeat for the other gains. If the servo buzzes or shakes, type `x` or switch the battery off, and write that down.

**Check that the servo forgets the change.** This is expected, but nobody has tested it on this servo.

1. Set the gain to half the factory number.
2. Switch the battery off, wait 10 seconds, switch it on, and type `scan`.
3. It should show the factory gain again. If it shows your number, the change was stored: type `gain` with the factory number, repeat the check, and report it.

**The gain that gives about 4 N·m per radian is the one we want.** Write it down, and set it again each time you switch the battery back on.

**Record a quick move.** This lets the training work out how heavy the moving gears feel, which matters a lot for balance. Do it at the gain you chose.

1. Clamp the servo with its shaft pointing **up**, so gravity doesn't push the arm round. Remove the arm.
2. Type `step`. Copy everything it prints, about 400 lines. Time 0 is the moment the command is sent, so the list also shows the reaction delay. Do this three times.
3. Fit the stick. Weigh about 200 g of coins in a small bag, and tape it tightly to the stick with its middle **10 cm** from the shaft. It must not swing or slide. Write down its exact weight, and the stick's weight and length.
4. Type `step` three more times and copy the results.

## 9. Check the current and the strength

This shows whether the torque limit protects the board's power supply, and how strong the servo really is. It pushes hard for two seconds at a time, so keep your fingers away.

1. Switch off. Move the multimeter's red probe to its **10 A socket** and select the 10 A DC range. Put it in the battery + line, so the current flows through it.
2. Clamp the servo firmly, so the stick rests level on a **kitchen scale**, touching it exactly 5 cm from the shaft. Use a screw head or a small coin as the touching point. Set the scale to zero.
3. Switch on, type `scan`, then `push`. It pushes three times, at limits 250, 400 and 500. Copy the RESULT lines, and write down the highest number on the multimeter and the grams on the scale for each push. Grams times 5, divided by 1000, gives kg·cm. We expect about 700 g at limit 500.
4. If the arm lifts off the scale, type `flip` and try again.
5. Take the arm off and type `move`. It swings back and forth for five seconds at each of the three limits. Copy the RESULT lines and the steady number on the multimeter for each.
6. **Move the red probe back to its normal socket.** Measuring a battery's voltage with it in the 10 A socket makes a short circuit.

| Current at limit 500 | Meaning |
| --- | --- |
| About 1 A or less, and clearly lower at 250 | The board can power three of them per leg |
| More than 1 A, or the same at both limits | Report it before ordering anything |

A multimeter shows only the average. If you can borrow an oscilloscope, also note how many times a second the current switches on and off while pushing. Around 1,000 to 2,000 would be bad news for the board, and 20,000 or more is fine.

## 10. Measure the heat

This load is 1.5 kg·cm, half of what the datasheet allows for long use, and more than the average walking load in simulation.

1. Set the gain from step 8, then set up the arm and the 300 g weight again as in step 7. Hang the bag **just above the table or floor**, because the motor lets go if it gets hot.
2. Type `heat 10` and follow the instructions. Stay beside it. Press Enter to stop early.
3. Copy the whole table. The program switches the motor off at 62 °C.

| Result after 10 minutes | Meaning |
| --- | --- |
| Below 50 °C and hardly rising | Good sign for keeping this servo |
| 50 to 61 °C, or still rising | Borderline. Expect short walks with rests |
| Reached 62 °C | Don't order the rest until we know why |

These limits are our own judgement. Inside the penguin there is less air, and walking is not the same as holding still.

## 11. Write it down

| Measurement | Result |
| --- | --- |
| Wire colours, from the ground side | |
| What was in the box | |
| Output discs: width, height, hole size and spacing, one or both sides | |
| Delay: starts moving, 63% of the way | |
| Stiffness, three tries | |
| Friction, three tries | |
| Quick moves with and without the weight (six lists), weight and distance | |
| Factory gain, damping and torque limit | |
| Stiffness and delay at each of the four gains | |
| Does it forget a new gain when switched off? | |
| Current at limits 250, 400 and 500, pushing and moving: servo reading and multimeter | |
| Grams on the scale at each limit, and the lowest voltage | |
| Temperature at the start and after 10 minutes | |
| Lead length | |

Where each result goes: the gain into `kHd1910` in [penguin_config.h](../../shared/include/penguin_config.h), but only once training has picked a value. Stiffness, friction, delay and gear inertia into [penguin.toml](../../../training/rl/penguin.toml), disc sizes into the [body design](../../../mechanical/cad/README.md), and the plug direction into the [board guide](../../../hardware/pcb/README.md).
