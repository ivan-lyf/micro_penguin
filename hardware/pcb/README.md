# Body circuit board

The board in the penguin's belly. It takes the battery, makes steady 5 V and 6 V, connects nine servos, and holds the plug-in brain, balance sensor and amplifier.

**Revision A. Finished on paper, never built. Do not order yet:** the body and parts still have to pass their final fit check against it.

| Front | Back |
| --- | --- |
| ![Front of the board](fab/board_front.png) | ![Back of the board](fab/board_back.png) |

| Checked with KiCad 9.0.9 | Result |
| --- | --- |
| Electrical rules (the circuit diagram) | 0 errors, 0 warnings |
| Design rules (the board) | 0 errors, every wire connected, board matches the diagram |
| Warnings left | 28, all about printed labels: plugs hang over the edge on purpose, and a few labels sit close together |

These checks can't tell whether the design works. The tests below do that.

## What is here

| File | Use |
| --- | --- |
| [fab/schematic.pdf](fab/schematic.pdf) | The circuit diagram, with notes |
| [fab/penguin_body_revA_gerbers.zip](fab/penguin_body_revA_gerbers.zip) | Upload this to the board factory |
| [fab/penguin_body_outline.step](fab/penguin_body_outline.step) | Bare board for the 3D body. Parts are not in it |
| [part-checks.md](part-checks.md) | What was compared with the datasheets, and what still needs a real part |
| [fab/paper_fit_check.pdf](fab/paper_fit_check.pdf) | Print at 100% and lay the real parts on it |
| [board-parts.csv](board-parts.csv) | Everything you solder on, with exact part numbers |
| `penguin_body.kicad_pro` | Open this in KiCad 9 to change the board |
| `tools/` | Scripts that generated the board. **Running them overwrites changes made by hand in KiCad** |

## Ordering the bare board

4 layers, 84 x 58 mm, 1.6 mm thick, 1 oz copper outside, any colour, lead-free HASL or ENIG finish. The factory's normal rules are enough: the thinnest gap is 0.2 mm and the smallest hole is 0.35 mm.

## How the circuit works

1. **Battery input.** XT30 plug, then a 7 A fuse (F1), then two transistors (Q1, Q2). One blocks a battery connected backwards. The other is the main switch, so the tiny slide switch never carries motor current.
2. **Charging.** The USB-C charger is a separate module on plug J2. When it has power, the board switches the robot off. The battery's balance plug goes to J3, and only its middle wire is used.
3. **Three converters.** U1 makes 5 V for the brains and sound. U2 makes 6 V for the right leg and flipper. U3 makes 6 V for the left leg, flipper and head. U1 is a 3 A chip. U2 and U3 are 5 A chips, so short peaks while the penguin gets up have room to spare. Plan for 3 A per side in steady use, because the wiring and the 7 A battery fuse set the limit. The firmware must still limit the servos' strength.
4. **Brain.** A XIAO ESP32S3 sits in sockets. Servo power stays off until it asks for it.
5. **Servo bus.** All nine servos share one signal wire. U7 talks and U8 listens.
6. **Head cable.** Carries 5 V, a serial link, and sound for the amplifier.

## Pins

| Body XIAO | GPIO | Job |
| --- | --- | --- |
| D0 | 1 | Servo power, high = on |
| D1 | 2 | Battery voltage divided by 5.016 |
| D2 | 3 | Balance sensor interrupt (optional) |
| D4, D5 | 5, 6 | I2C data, clock. Sensor at 0x68 |
| D6, D7 | 43, 44 | Link to head: transmit, receive |
| D8, D9 | 7, 8 | Servo bus: transmit, receive |
| D3, D10 | 4, 9 | Free |

| Head cable J5 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Signal | 5 V | Ground | Body to head | Head to body | Ground | Bit clock | Left/right clock | Sound data |
| Head XIAO GPIO | 5V pin | GND | 44 | 43 | GND | 2 | 4 | 5 |

Other plugs, from pin 1: servos are ground, 6 V, signal. Charger J2 is USB 5 V, USB ground, B+, BM, B-. Outside-converter holes J7 are battery, ground, 6 V right, 6 V left.

## Which way is which

Left and right always mean the **penguin's** left and right. The battery plug is at the front, and the brain and switch are at the back. Seen from above with the front edge nearest you, the penguin's right leg is on your left.

The balance sensor lies flat with its chip facing **up**. It hangs from its pin row towards the front:

| Arrow on the sensor | Points to |
| --- | --- |
| X | The penguin's front |
| Y | The penguin's left |
| Z (not printed) | Up |

This comes from the usual GY-521 layout, where X points away from the pin row and VCC is pin 1. It was compared with [another project that checked its fitted module](https://github.com/laurigates/mcu-tinkering-lab/pull/770), not with ours. Copies from different makers could differ, so check yours in two steps:

1. **Before soldering:** hold it above the board with the chip up and VCC over the VCC hole. X must point to the front edge and Y to the penguin's left. If not, change the sensor direction setting in the firmware.
2. **With firmware running and servos limp:** type `tiltcheck` and follow it, as described in the [firmware guide](../../firmware/README.md). The penguin refuses to stand until this passes. Flat gives about +1 g on Z. Lifting the front edge makes X positive. Lifting the penguin's left side makes Y positive.

A wrong sign would make it push itself over.

## Soldering order

Solder the small, flat parts first. Test the 5 V part before adding the rest, so a mistake stays cheap.

1. U1, U2, U3, U7, U8, Q1 to Q4. Match the dot or bar on the chip to the triangle on the board.
   - U2 and U3 have a metal pad underneath. Solder the eight legs first. Then turn the board over and feed solder into the 1.5 mm hole behind each chip until it joins the pad. Hold the iron there a few seconds, because the board draws heat away.
   - U1 looks almost the same but has no metal pad. Don't mix them up.
2. All 0805 and 1206 resistors and capacitors.
3. Diodes D1 to D11, LEDs, fuses, coils, switch. The bar on each diode goes to the side with the printed bar.
4. Plugs, sockets and the three tall capacitors. The long leg goes to "+".
5. After the voltage tests: the balance sensor and amplifier. Solder both directly on their pin strips, **without sockets**, or they will hit the flipper servos. Leave the amplifier's green screw terminal off.

**Before soldering a module, check that its printed pin names match the names on the back of the board.** Other versions of these modules can have a different order.

## First power-up

Use a multimeter, and leave servos and brain unplugged. A bench supply set to 7.4 V and 0.2 A is much safer than the battery.

| Step | Do this | Expect |
| --- | --- | --- |
| 1 | Before any power, measure resistance from TP1, TP2 and TP3 to TP4 | No short circuit |
| 2 | Read the battery label, then measure the battery by itself | The label says 2S, 7.6 V. The meter reads between 6 V and 8.8 V. Never connect a battery that reads higher: it has too many cells and would destroy parts |
| 3 | Leave the charger unplugged. Check the battery plug: "+" on the battery meets "+" on the board | Match. Stop if not. The board survives a reversed battery, but the charger may not |
| 4 | Power on, switch on, measure TP1 | About the supply voltage |
| 5 | Measure TP2 | 4.8 to 5.2 V, LED D7 lit |
| 6 | With the brain still unplugged, join socket hole D0 to TP2 through a 1k resistor. This turns servo power on | 5.75 to 6.25 V on both 6 V pins of J7, LEDs D8 and D9 lit |
| 7 | Charger module, not yet connected: feed it USB-C | 8.4 V, **not** 12.6 V, and a current setting of 1 A or less |
| 8 | One servo plug: compare its wires with the board. Ground must meet the pin marked GND | If it is reversed, lift the pins out of the plastic housing and swap the two outer ones |
| 9 | One servo at a time, then the rest | Each one answers |
| 10 | With the balance sensor fitted, run `tiltcheck` from the [firmware guide](../../firmware/README.md): flat, front lifted, left side lifted | The check passes. Until then the servos stay limp |

**Step 8 matters.** The servo's datasheet gives the pin order, but it has not been compared with a real plug yet. A reversed plug can damage the servo and the board.

## If something fails

| Problem | Repair |
| --- | --- |
| A 6 V converter doesn't work | Remove its coil (L2 or L3) and wire an outside 6 V converter to J7 |
| The right leg makes its 6 V jump up and down | Solder a second EEU-FR1C221 capacitor to J7 **from underneath the board**, lying flat: minus leg in hole 2, plus leg in hole 3. It can't go on top, because the balance sensor covers J7. Hole 1 is the square one. Point its body towards the back of the penguin, and cover it with tape or heat-shrink. It must not hang more than 7 mm below the board. Tie the leg wires to the side, away from it |
| The switch is broken or sold out | Join the two pads that the "ON" position connects, or solder any small switch to them with wires |
| A brain, sensor or amplifier dies | Replace the module |
| The board itself is damaged | Factories usually make five, so there are spares |

## Height limits

The tallest part is the brain in its sockets, about 16 mm. It stands at the back, on the penguin's right, 17 to 34.8 mm from the board's edge. The three tall capacitors are 11 to 12 mm. Everything under the flipper servos is meant to stay below 11 mm; measure a servo plug in its socket to confirm.

## Regenerating the board

From `tools/`, with KiCad 9 and Python 3:

```
python3 make_footprints.py .. <KiCad footprints folder>
python3 make_schematic.py <KiCad symbols folder> ..
kicad-cli sch export netlist --format kicadxml -o net.xml ../penguin_body.kicad_sch
python3 make_board.py .. net.xml <KiCad footprints folder>
python3 board_io.py apply ../penguin_body.kicad_pcb routes.json
sh export_fab.sh
```

`routes.json` holds the finished wiring. `router.py` makes a new one after parts have moved, from the output of `board_io.py dump`.
