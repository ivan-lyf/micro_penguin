# How the penguin’s circuit board works

The board does four jobs: it protects the battery, turns battery voltage into steady 5 V and 6 V, carries messages between the brain and nine servos, and gives every part a plug. This guide goes circuit by circuit. Keep the [circuit diagram](../hardware/pcb/fab/schematic.pdf) and the [board picture](../hardware/pcb/fab/board_front.png) open beside it.

## How to read the two drawings

The **circuit diagram** (schematic) shows what connects to what. Distance means nothing on it. Two wires with the same name, such as VBAT, are connected even with no line between them.

The **layout** shows where the copper really goes. Distance means everything there, because real copper has resistance and picks up noise. Learn the diagram first, then find each group of parts on the board.

Every part has a letter and number: R resistor, C capacitor, L coil, D diode, Q transistor, U chip, J plug, F fuse.

## 1. Battery input and switch

**Parts:** J1, F1, Q1, Q2, R1, C1, R2, SW1, D1, C2 (diagram page 2)

- **F1, 7 A fuse.** A LiPo can deliver enough current to start a fire. The fuse is the first thing after the plug, so almost any short on the board blows it.
- **Q1 blocks a backwards battery.** It is a transistor used as a one-way valve. A diode would also work, but it wastes about half a volt. This transistor wastes far less.
- **Q2 is the real power switch.** The tiny slide switch only carries a control signal of about a tenth of a milliamp. Q2 carries the amps.
- **R1, C1 and R2 slow the turn-on** to roughly ten milliseconds. Without them, the empty capacitors would pull a large spark of current at once.
- **D1 absorbs voltage spikes** that could kill the converter chips. **C2 is a small reservoir** for sudden demand.

**Look for on the board:** the very wide copper from J1 through F1, Q1 and Q2. Wide copper has less resistance, so it wastes less and stays cooler.

## 2. Charging lock-out

**Parts:** J2, J3, F2, Q3, Q4, R3, R4, R5 (page 2)

The USB-C charger is a separate small module. Charging while the motors run would confuse it, so the board makes that impossible. USB power turns on Q4, Q4 turns off Q3, and Q3 was the only thing keeping the main switch on.

This is logic built from two transistors. It works even if the software has crashed.

The battery is two cells in a row. J3 taps the point between them so the charger can keep them equal. F2 protects that thin wire and resets itself after a fault.

## 3. The three voltage converters

**Parts:** U1, U2, U3 and the parts around each (page 3)

The battery drifts from 8.4 V down to about 6.6 V. The brains need 5 V and the servos want about 6 V. A resistor could drop the voltage, but it would burn the difference as heat.

A switching converter instead connects the coil to the battery and disconnects it, 570,000 times a second. The coil smooths those pulses into steady current, so little is wasted.

| Part | Job | Why this value |
| --- | --- | --- |
| 10 uF capacitors at the input | Supply the fast pulses | They must sit right beside the chip |
| Coil, 6.8 uH | Stores and smooths energy | Keeps the ripple near 0.5 A, and handles 4.5 A |
| Diode B340A | Carries the coil’s current while the switch is off | Rated 3 A, with a low voltage drop |
| 22 uF capacitors at the output | Smooth the result | Two per converter |
| Two feedback resistors | Set the output voltage | See below |
| 49.9k (30.1k at the 6 V converters), 4.7 nF and 39 pF | Stop the converter overreacting | Calculated for a stable response |

**Setting the voltage.** The chip adjusts itself until its feedback pin sees 0.8 V. The resistors divide the output down to that. The output is 0.8 x (1 + top / bottom):

- 5 V: 0.8 x (1 + 10 / 1.91) = 4.99 V
- 6 V: 0.8 x (1 + 10 / 1.54) = 5.99 V

Try it yourself: which bottom resistor would give 5.5 V with a 10k on top? The answer is at the end.

**Why three converters?** A stalled servo pulls about 1 A. Two 6 V converters share the load, and the brain has its own 5 V, so a struggling leg can’t easily restart the brain. The limit is real: each side is planned for 3 A in steady use, but nine stalled servos would want more. The 6 V converters use a 5 A version of the chip, so short peaks have room to spare.

**Look for on the board:** the input capacitors, chip and diode packed tightly together. The current there jumps on and off, and a long loop would act like a radio transmitter. This is the most important layout habit to learn from this board.

## 4. The brain

**Parts:** U4, R42, R43, R6, R7 (page 4)

The brain is a ready-made XIAO ESP32S3 module in sockets. It has its own USB plug and antenna, which are hard to get right on a first board. If it dies, you swap it.

- **R43 pulls the servo power line to ground.** While the brain starts, its pins float. Without R43 the legs could twitch at power-on.
- **R6 and R7 divide the battery voltage by five**, because the brain’s pins must never see more than 3.3 V. A full 8.4 V battery reads as about 1.67 V.

## 5. Balance sensor and sound

**Parts:** U5, U6, J5 (page 4)

The balance sensor talks over I2C, which uses two wires: one for data and one for the clock. It sits near the middle of the board, so turning shakes it less.

The amplifier gets digital sound from the head over the 8-wire cable. That cable has two ground wires, because every signal needs a path back.

## 6. The servo bus

**Parts:** U7, U8, R60, R61, R62, J10 to J18 (page 5)

All nine servos share one signal wire, like people taking turns on one radio channel. Each servo only answers to its own number.

- **U7 talks.** It only ever pulls the wire low. R61 pulls it back high. That way two talkers can’t fight each other with full force.
- **U8 listens** all the time, so the brain also hears its own words and has to ignore them.

## 7. Four layers of copper

| Layer | Carries |
| --- | --- |
| Top | Parts, wide power copper, short signals |
| Inside 1 | Ground only, unbroken |
| Inside 2 | Battery voltage, plus 5 V and 6 V |
| Bottom | Signals, with ground around them |

I first tried two layers. The wires cut the ground into islands, and heavy current had to squeeze through tiny holes. A full ground layer gives every signal a short way home. The small plated holes joining layers are called **vias**. The larger ones carry motor power.

## What the checks prove, and what they don’t

Both KiCad checks finish with 0 errors. That proves every wire is connected and no copper is too close together. It doesn’t prove the design is right.

While reviewing it by hand I found one protection diode drawn backwards, which would have shorted the battery. The checks had passed it. I also found two modules drawn mirrored. All three are fixed. **Always compare a drawing with the real part.**

One such question is still open: which end of a real servo plug is pin 1. Check it with a multimeter before plugging in the first servo.

## Good ways to learn from this board

1. Follow the battery’s path on the diagram with your finger, from J1 to a servo plug. Then find the same path on the board picture.
2. Open the project in KiCad and click one wire. Everything connected to it lights up.
3. Practise soldering on a cheap kit first, then start with the 5 V part and test it before adding more. The order is in the [build notes](../hardware/pcb/README.md).

**Answer:** 5.5 / 0.8 = 6.875, so the bottom resistor is 10k / 5.875 = 1.70k. The nearest standard value is 1.69k.

## Sources

Chip behaviour: [TPS54331 datasheet, Texas Instruments](https://www.ti.com/lit/ds/symlink/tps54331.pdf). Servo figures: [SCS0009 datasheet](https://pages.switch-science.com/comparison/files/feetech/serial-scs/SCS0009_datasheet.pdf). Everything else is in the [project files](../hardware/pcb).
