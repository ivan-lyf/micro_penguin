# Part checks

Every part on revision A compared with its maker's data, on 2026-12-31. Drawings were read as text, so shapes that exist only as pictures could not be checked. Those are marked.

**Result: no pad, hole or polarity had to change.** The two 6 V converter chips were later swapped for a stronger version. Nothing here has been checked against a real part yet.

## Chips and semiconductors

| Part | Compared | Result |
| --- | --- | --- |
| U1, TPS54331DR | All 8 pins, voltage, enable limit, feedback voltage | Match the [datasheet](https://www.ti.com/lit/ds/symlink/tps54331.pdf) |
| U2, U3, TPS54531DDAR | All 8 pins, ground pad underneath, voltage, feedback voltage | Match the [datasheet](https://www.ti.com/lit/gpn/tps54531). Added after simulation showed 2.8 A peaks. Guaranteed current limit is at least 5.5 A, against 3.5 A for U1. The size of the pad underneath comes from KiCad's library |
| Q1, Q2, AO4407A | Voltage and gate limits; pins 1 to 3 source, 4 gate, 5 to 8 drain | Limits match the [datasheet](https://www.aosmd.com/sites/default/files/res/datasheets/AO4407A.pdf). Pin numbers come from KiCad's library, because the datasheet's pin picture wasn't readable |
| Q3, Q4, 2N7002 | Gate limits; pins gate, source, drain | Limits match. Pin numbers come from KiCad's library |
| U7, U8, SN74LVC1G125 | Pins 1 enable, 2 in, 3 ground, 4 out, 5 power | Match the datasheet's list for a sister package. Enable is active low, as drawn |
| D1, SMBJ12A | Band goes to battery plus | Correct. It was backwards in the first draft |
| D2 to D4, D10, D11, B340A | Band goes to the coil side (D2 to D4) or to the brain or head (D10, D11) | Correct |

## Passive parts and fuses

| Part | Result |
| --- | --- |
| Coils SRP7028A-6R8M, or substitute 8R2M | Same case. Pads 8.4 mm overall, 2.5 mm gap, 3.5 mm wide, as the [datasheet](https://datasheet.lcsc.com/datasheet/pdf/9fb4be63a90d06798a3980bc92e484c4.pdf?productCode=C913186) recommends |
| Capacitors EEU-FR1C221 and EEU-FR1C471 | 6.3 x 11.2 mm with 2.5 mm legs, and 8 x 11.5 mm with 3.5 mm legs. Both match |
| Fuse F1, 0451007.MRL | Pads match the datasheet's 6.86, 1.96 and 3.15 mm figures |
| Fuse F2, 1812L050PR | 4.4 to 4.7 mm body fits the pads |
| 0805 and 1206 parts | Standard sizes, with longer pads for hand soldering |

## Plugs, switch and modules

| Part | Result |
| --- | --- |
| J1, XT30PW-M | Holes match. The maker's drawing shows no + or -. [Another project](https://github.com/muni-works/rook/pull/79) found from a photo that - is where this board puts it, and [a second one](https://github.com/sidrk-dev/regen-clamp-board) reached the same answer from the housing shape. **Check the marks on yours** |
| Servo plugs, Molex 5267 and 5268 | Pitch and hole size match. **Which end of a real servo plug is ground is not confirmed** |
| J2, J3, J5, JST | Pitch matches. J3 uses only its middle pin, so it can't be reversed |
| SW1, PCM12SMTR, or substitute MSK12C02 | The pegs line up and all legs of both types land on the pads, within about 0.2 mm. The levers reach equally far. The ON side is worked out from the drawing |
| U4, XIAO ESP32S3 | Pin names match [Seeed's table](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started), including the diode Seeed asks for on the 5 V pin |
| U5, GY-521 | Pin order matches other projects that checked real modules |
| U6, MAX98357A | Pin order matches Adafruit's board. Copies can differ |

## Behaviour to expect

The converters can't pass more than about 90% of the battery's voltage. Below about 7 V under load, the servos' 6 V sinks towards 5.5 V. The servos accept that, but they get weaker.

## What needs a real part

Print [paper_fit_check.pdf](fab/paper_fit_check.pdf) at 100% scale. The board outline must measure 84 mm across. Then lay each part on it:

1. **Servo plug:** with a multimeter, find the ground wire. It must meet the pin marked GND.
2. **Battery plug:** the moulded + must be on the board's + side.
3. **Balance sensor and amplifier:** pin names in the same order, body on the correct side.
4. **Brain:** both pin rows line up, with USB at the back edge.
5. **Charger:** 8.4 V, 1 A or less, and pads B+, BM and B-.
6. **Heights:** a fitted servo plug, and the brain in its sockets.
7. **Amplifier copies:** Adafruit-type boards have a resistor that holds the SD pin on. A copy without one stays silent. The repair is a 1M resistor from SD to VIN.
8. **Switch:** with a multimeter, check that the side marked ON really is on. A swapped switch does no harm.
