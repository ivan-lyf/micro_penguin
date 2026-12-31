# Parts list

**Draft. Do not order yet.** **The leg servo may change:** the stronger Feetech HD-1910-C001 is proposed for the six leg joints, with the SCS0009 kept for the head and flippers. It is not confirmed, so the prices and tables below still describe nine SCS0009. The decision waits until [one HD-1910 has been tested](../firmware/tools/servo_test/README.md). The circuit board and the printed body also still have to pass their fit checks against these parts.

The limit is 500 CAD, covering parts, tax, delivery, printing and the circuit board. Bought in Canada, the planned total is now **511 CAD, over the limit**, because the finished board costs more than first planned. About 210 CAD of that is estimates rather than quoted prices. The biggest possible saving is the servos: Seeed Studio lists them about 49 CAD cheaper for ten, before delivery, which is not checked.

Buying inside China could bring the total down to about 335 CAD, mostly estimated: see [buying-in-china.md](buying-in-china.md).

Prices are in CAD and were looked up on 2026-12-31. "Live page" means the current shop page was read. "Saved page" means an older copy was read, so check it again. The same list is in [parts.csv](parts.csv).

## What to buy

| Ref | Part | Part number | Qty | Each | Supplier | Price basis |
| --- | --- | --- | --- | --- | --- | --- |
| A1 | Feetech SCS0009 smart servo, pack of 10 | SCS0009 (SC-0090-C001) | 1 | 178.75 | [Polar Parts](https://polarparts.ca/products/feetech-scs0009-serial-bus-micro-servo-2-3-kg-cm) | live page |
| A2 | XIAO ESP32S3 Sense, with camera | Seeed 113991115 | 1 | 22.20 | [DigiKey](https://www.digikey.ca/en/products/detail/seeed-technology-co-ltd/113991115/18724504) | saved page, Oct 2026 |
| A3 | GNB 2S 1100 mAh HV 60C LiPo, XT30 | GNB 1100mAh 2S HV 60C XT30 | 1 | 15.99 | [Rotor Village](https://rotorvillage.ca/gnb-long-range-1100mah-2s-hv-60c-lipo-xt30/) | live page, 5 left |
| A4 | USB-C charger module for 2-cell lithium packs, with balancing | IP2326 module, 2S version, pads VIN GND B+ B- BM | 2 | 6.00 | [No shop confirmed yet](https://robiz.net/en-gb/ip2326) | allowance; link shows the board type |
| A5 | 28 mm speaker, 8 ohm, 2 W, wire leads | Same Sky CMS-28528N-L152 | 1 | 7.26 | [DigiKey](https://www.digikey.com/en/products/detail/cui-devices/CMS-28528N-L152/6137734) | live page, 5.04 USD converted |
| A6 | XIAO ESP32S3, no camera | Seeed 113991114 | 1 | 11.96 | [DigiKey](https://www.digikey.ca/en/products/detail/seeed-technology-co-ltd/113991114/19285530) | saved page, Oct 2026 |
| A7 | MPU-6050 balance sensor module | GY-521 | 2 | 4.88 | [Polar Parts](https://polarparts.ca/categories/sensors) | live page |
| A10 | MAX98357A amplifier module, 7 pins | MAX98357A | 1 | 10.19 | [Polar Parts](https://polarparts.ca/products/max98357a-i2s-3w-class-d-amplifier-breakout) | saved page, Dec 2026 |
| A8 | Servo plug housings and crimp pins | Molex 50-37-5033 and 08-70-1040 | 1 | 5.00 | [DigiKey](https://digikey.com/product-detail/en/molex-llc/0050375033/WM18874-ND/280419) | allowance |
| A11 | Cable plugs: one JST XH 5-pin for the charger, two JST PH 8-pin for the head cable, with crimps, or a ready-made 8-wire cable | JST XHP-5, PHR-8 | 1 set | 6.00 | Any | allowance |
| A9 | Screws, inserts, bearings, magnets, wire, foam tape | sizes in [the table below](#screws-and-small-hardware) | 1 | 25.00 | Any | allowance |

| Cost | CAD |
| --- | --- |
| Items above | 304.11 |
| Sales tax at 12% (British Columbia) | 36.49 |
| Delivery, allowance (DigiKey free above 100 CAD) | 40.00 |
| 3D printing, estimate | 45.00 |
| Bare circuit boards and the parts soldered to them, estimate of 80 to 90 | 85.00 |
| **Planned total** | **510.60** |

Parts soldered to the circuit board are in [pcb/board-parts.csv](pcb/board-parts.csv). Tools are not included: soldering iron, multimeter, small screwdrivers.

## Screws and small hardware

Counts come from the second body draft and may still change. Speaker and head board mounts may add up to 6 small screws.

| Part | 中文 | Needed | Buy | Used for |
| --- | --- | --- | --- | --- |
| M2x6 self-tapping screw | M2x6 自攻螺丝 | 18 | 30 | Servo ears |
| M2x8 self-tapping screw | M2x8 自攻螺丝 | 4 | 10 | Leg covers |
| M2x5 self-tapping screw | M2x5 自攻螺丝 | 18 | 30 | Horn adapters |
| M2x4 screw | M2x4 螺丝 | 9 | 15 | Centre of each servo horn |
| Bearing 3 x 6 x 2.5 mm, MR63ZZ | MR63ZZ 轴承 3x6x2.5 | 4 | 6 | Far side of each hip and ankle |
| M3x6 screw | M3x6 螺丝 | 4 | 10 | Bearings |
| M3 washer, 0.5 mm thick | M3 平垫片 厚0.5 | 4 | 10 | Bearings |
| M3 thin nut, 1.8 mm high | M3 薄螺母 厚1.8 | 4 | 10 | Bearings. The standard 2.4 mm nut doesn't fit |
| M2.5x6 screw | M2.5x6 螺丝 | 14 | 25 | Shell, frame and board |
| M2.5 heat-set insert, 3.5 mm long, for a 3.5 mm hole | M2.5 热熔铜螺母 长3.5 | 14 | 25 | Shell, frame and board |
| Round magnet, 6 x 2 mm | 6x2 圆形强磁铁 | 4 | 8 | Belly hatch |

## What each part is for

| Ref | Purpose | Acceptable substitute |
| --- | --- | --- |
| A1 | Six leg joints, one head joint, two flippers, one spare | SC-0090-C013 (dual shaft) only if the frame is changed to suit |
| A2 | Head board with camera and microphone | Older version with OV2640 camera |
| A3 | Main battery | Any 2S pack, 800 to 1100 mAh, XT30, no bigger than 17 x 25 x 60 mm. The shop page also says 11.1 V, which looks like a mistake: it calls the pack 2S, and other shops list it at 7.6 V. Check that the label says **2S, 7.6 V** before connecting it, because a 3-cell pack would destroy the servos |
| A4 | Charges the battery inside the robot from USB-C; one is a spare | Any IP2326 board with a cell-middle (BM) pad, set to 8.4 V and at most 1 A |
| A5 | Voice replies | Any 28 mm, 8 ohm, 1 to 2 W speaker up to 6 mm deep |
| A6 | Body brain, plugged into sockets on the circuit board | A2 fits the same sockets |
| A7 | Balance sensor, plus one spare | None without a firmware change |
| A10 | Drives the speaker | Any MAX98357A module with pins in the order LRC, BCLK, DIN, GAIN, SD, GND, VIN |
| A8 | Repair or lengthen servo leads | Ready-made 5264 3-pin servo extension leads |
| A11 | Joins the charger and the head to the board | A ready-made cable with the same plugs. Check the wire order before use |
| A9 | Assembly | Same sizes from any shop |

## Fit checks

| Check | Result |
| --- | --- |
| Servo voltage | Servos accept 4 to 7.4 V. The board must feed them 6 V, never the battery directly |
| Servo current | 1.0 A each at stall. Each side has a 3 A converter: right leg and flipper on one, left leg, flipper and head on the other. That covers one whole leg stalled, but not every servo at once |
| Servo plug | 5264-3P. The datasheet gives pin 1 ground, pin 2 power, pin 3 signal. **Which end of a real plug is pin 1 is not confirmed.** Compare a real plug with the board before connecting it. If it is reversed, swap the two outer pins in the plug |
| Module mounting | The balance sensor and the amplifier are soldered straight to the board, without sockets, or they hit the flipper servos |
| Servo signal | The servo reads 2 V and above as high, so the ESP32's 3.3 V signal works |
| Weight | About 415 g with the second body draft, 5 g under the 420 g limit. In [simulation](../training/waddle/check_body_draft.py) at 390 to 430 g the penguin walks for 20 seconds on normal and grippy floors, and turns about 200 degrees in 20 seconds. On slippery floors the walk can fall after about 16 seconds. Balance training has to fix that |
| Charging | About 0.75 to 1 A into the battery, so roughly 1.5 to 2 hours. Use a USB-C supply of 15 W or more. Balancing is weak (20 to 40 mA), so check both cells now and then |
| Battery | High-voltage type, 8.7 V at its limit. The board must accept at least that. Charge to 8.4 V |
| Battery plug | XT30 on the pack, XT30 on the board |
| Weight | Battery is 46 g, 28 g lighter than first planned |
| Board size | 84 x 58 mm, 4 layers, lying flat, with cut corners. The body fits it with about 1 mm to spare |
| Servo mounting holes | Checked against the maker's 3D model: ears 32.5 mm end to end, 2.0 mm holes 28.5 mm apart, shaft 5.95 mm from the end of the case |
| Speaker | 28.0 mm across, at most 5.2 mm deep. One shop lists the wires as only 28 mm long, so plan to extend them |
| Servo horns | **Open.** The Polar Parts packing list shows no horns, but the body needs nine. [Seeed Studio](https://www.seeedstudio.com/Feetech-SCS0009-Servo-p-6535.html) sells the same servo at 8.99 USD each for ten or more, and [a reseller](https://www.pakronics.com.au/products/feetech-scs0009-ultra-compact-servo-6v-2-3kg-for-amazing-hand-ss100067882) lists three horns and screws with each. Its delivery cost to Canada is not checked |

Servo figures come from the [Feetech SCS0009 datasheet](https://pages.switch-science.com/comparison/files/feetech/serial-scs/SCS0009_datasheet.pdf).

## Why these servos

| Servo | Life test | Stall at 6 V | Weight | Price each | Effect on the total |
| --- | --- | --- | --- | --- | --- |
| **SCS0009, provisional choice** | 50,000 cycles | 2.3 kg·cm | 13 g | about 18 CAD in a ten-pack | in the planned total, nine used and one spare |
| [HD-1910](https://aifitlab.com/products/feetech-hd1910-servo-motor) | [100,000 cycles](https://akizukidenshi.com/goodsaffix/HD-1910-C001.pdf), at about five times the load | 12 kg·cm | 21 g | 29 USD, about 42 CAD | over 500 CAD, even with only six |
| [STS3032](https://aifitlab.com/products/feetech-sts3032-servo-motor) | Not checked | 4.5 kg·cm | 20 g | 40 USD, about 58 CAD | over 500 CAD, even with only six |

The HD-1910 is the better servo: stronger, cooler, longer lasting, and with a sensor that does not wear by contact. It breaks the 500 CAD limit even without spares, adds about 47 g, and is larger. It is the natural upgrade for a second version. Stronger servos did not let the simulated robot carry more, because balance is the limit.

## If the leg servos change to the HD-1910

**Provisional.** This comes from the [body model with six HD-1910](../mechanical/cad/README.md), before spares. It may change again while standing up, sitting down and the backflip are simulated. It would replace the matching rows in the screws table.

| Part | Quantity | For |
| --- | --- | --- |
| M2x6 self-tapping screw | 30 | 24 for the leg servo cases, 6 for the head and flipper servos |
| M2x5 self-tapping screw | 46 | 40 for the leg servo discs, 6 for the small horn adapters. The 8 screws one seller packs with each servo may cover the discs |
| M2x4 screw | 3 | Small servo horns |
| M2.5x6 screw and heat-set insert | 14 of each | Unchanged |
| Magnet | 4 | Unchanged |
| Clear acrylic disc, 10 mm wide, 1 mm thick | 2, plus a few spare | Eye windows |

- **No longer needed:** the leg bearings with their M3 screws and nuts, and the four M2x8 screws.
- **Leg cable lengths, servo to board, rough:** hip roll 12 cm, hip pitch 15 cm, ankle 22 cm. Put the splices inside the body, not in the legs.
- **Check on a real servo first:** screw lengths, because the hole depth comes only from the maker's 3D file, and whether both output discs are in the box. The legs need both.

## What is most likely to go wrong

1. **Servos wear out.** The maker's life test is 50,000 cycles of 60 degrees at one fifth of full strength. Walking uses about 21 degrees per step at the hips but roughly 1.7 times the test load, so expect somewhere between 8 and 25 hours of walking. This is an estimate. Practise in simulation and save the real robot for testing.
2. **The leg servos overheat.** With the [retrained walk](../training/rl/README.md) in simulation, the busiest servo works at about 0.2 times what it can sustain while standing (worst case 0.4), and 1.0 to 1.2 times while walking (worst case 2.2, if the real servo is stiff or slow). So standing is fine, but walking without breaks is at the limit. Plan on short walks with rests. Firmware watches the temperature and stops the walk before the servo gets too hot. **The full order waits until [one real servo has passed its test](../firmware/tools/servo_test/README.md).**
3. **The board has a mistake.** The body brain plugs in, and the balance sensor and amplifier are separate modules that can be desoldered. Factories usually make five boards, so there are spares. The board also has solder holes for an outside 6 V converter.
4. **Printed parts don't fit.** Print one hip joint first and try a real servo in it before printing the rest.
5. **The battery is damaged.** Never run it below about 6.6 V, and stop using it if it swells.
6. **The charger module is the wrong version.** Boards sold under this name differ. Before connecting a battery, check that the output is set to 8.4 V, not 12.6 V, and that the current resistor gives 1 A or less. Never leave it charging unattended.
7. **More than one servo fails.** There is one spare. A flipper servo is the same part, so it can stand in for a leg.

## What the firmware must support

This is what the parts need from the software. For what is built so far, and what is untested, see the [firmware guide](../firmware/README.md). The pins below come from the finished [circuit board](pcb/README.md#pins) and match [penguin_config.h](../firmware/shared/include/penguin_config.h). GPIO is the chip's own pin number.

| Part | Connection | How often | Firmware must | Existing code |
| --- | --- | --- | --- | --- |
| Nine servos (A1): legs, head, flippers | One shared serial line, 1 Mbps, one wire for both directions. Body GPIO 7 sends, 8 receives, 1 switches servo power (high is on) | Write targets and read positions 50 times a second; read load, voltage and temperature about once a second | Give each servo its own ID before assembly, avoid driving the head hard while a leg is overloaded, discard the echo of its own messages, limit joint angles, keep servo power off until the brain has started, move slowly to standing, go limp if the robot falls or a servo stops answering | [scservo](https://github.com/workloads/scservo) for Arduino and ESP32, GPL-3.0. Its support for this exact servo still needs a test |
| Balance sensor (A7) | I2C at address 0x68. Body GPIO 5 data, 6 clock, 3 optional interrupt | At least 200 times a second | Measure its resting offset at start-up while still, and combine its readings into a tilt angle | Common open MPU-6050 drivers |
| Walking policy | Runs on the body chip | 50 times a second, highest priority | Read sensors, run the network, send joint targets. Stop safely if a cycle is missed repeatedly | ESP-DL or a small hand-written network |
| Battery voltage | Body GPIO 2, analog, battery voltage divided by 5.016 | About 10 times a second, averaged | Warn at 7.0 V. At 6.6 V, stand still and chirp for 20 seconds, then switch the servos off. At 6.2 V, switch them off at once. The penguin can't sit down and will tip over, so hold it when it chirps | ESP-IDF ADC driver |
| Link between head and body | Serial, 115200 baud. GPIO 43 sends and 44 receives on both boards | Requests about 10 times a second | Accept only speed and turn requests, and stop walking if messages stop for half a second | Simple custom messages with a checksum |
| Camera on A2 | Built into the head board | 5 to 10 pictures a second | Find a person or a red ball on the robot. Send pictures to a PC when asked, and drop old ones instead of queueing | Espressif esp32-camera |
| Microphone on A2 | Built into the head board | Continuous, 16 kHz | Listen for the wake word, then match set phrases. Ignore sound while the speaker plays | Espressif ESP-SR |
| Speaker (A5) and amplifier (A10) | I2S digital audio. Head GPIO 2 bit clock, 4 left/right clock, 5 data | When answering | Chirp in reply, and stay muted at start-up and between sounds. **Still to do:** spoken replies | ESP-IDF I2S driver |
| Wi-Fi to the PC | Built into the head board | Continuous when available | Reconnect by itself, and keep set phrases working without it | ESP-IDF |
| Charger (A4) | None | | No firmware needed. Plugging in USB-C switches the robot off | |
| Battery, converters, screws | None | | No firmware needed | |

**What must run together.** The body chip only balances and walks. Everything slow or unpredictable, meaning sound, pictures and Wi-Fi, runs on the head board. If the head board crashes, the penguin must stop and stay standing.

## What it can understand without a PC

| Ability | On the robot | Needs a PC on the same Wi-Fi |
| --- | --- | --- |
| Speech | A wake word and a fixed list of phrases, using [ESP-SR](https://docs.espressif.com/projects/esp-sr/en/latest/esp32s3/benchmark/README.html). Together the two models take about 14 ms of every 32 ms, before sound clean-up | Free sentences and conversation, **still to do** |
| Sight | Finding and following a person or a red ball | Describing a scene or finding any named object |
| Talking back | Chirps today. Spoken replies are wanted but **still to do** | New sentences, **still to do** |

None of this has run on a real chip yet, including speech, sight and Wi-Fi together on one head board.
