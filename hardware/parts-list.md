# Parts list

**Draft. Do not order yet.** The motors were chosen from simulation: six strong HD-1910 servos for the legs, and three small SCS0009 for the head and flippers. Before the full order, [one HD-1910 has to pass its test](../firmware/tools/servo_test/README.md), and the changed body has to pass its fit check.

The limit is 500 CAD, covering parts, tax, delivery, printing and the circuit board.

| Where you buy | Planned total | Within the limit? |
| --- | --- | --- |
| Inside China, two spare leg servos | about 410 to 480 CAD, mostly estimates | Yes, but with little room at the high end |
| Online from Canada, one spare leg servo | about 750 CAD | **No** |

The strong servos make the difference. Shops that ship abroad ask 25 to 33 USD each, while Chinese build lists show 83 to 119 CNY, about 18 to 26 CAD. **The plan is therefore to buy inside China:** see [buying-in-china.md](buying-in-china.md). The table below is for anyone who can't.

Prices are in CAD and were looked up on 2026-12-31. "Live page" means the current shop page was read. "Saved page" means an older copy was read, so check it again. The same list is in [parts.csv](parts.csv).

## What to buy

| Ref | Part | Part number | Qty | Each | Supplier | Price basis |
| --- | --- | --- | --- | --- | --- | --- |
| A1 | Feetech HD-1910 smart servo, for the legs | HD-1910-C001 | 7 | 35.76 | [microduck-robot.com](https://microduck-robot.com/shop/hd1910m/) | saved page, 24.81 USD converted, 100 USD minimum order |
| A12 | Feetech SCS0009 smart servo, pack of 5, for the head and flippers | SCS0009 (SC-0090-C001) | 1 | 96.15 | [Polar Parts](https://polarparts.ca/products/feetech-scs0009-serial-bus-micro-servo-2-3-kg-cm) | live page |
| A2 | XIAO ESP32S3 Sense, with camera | Seeed 113991115 | 1 | 22.20 | [DigiKey](https://www.digikey.ca/en/products/detail/seeed-technology-co-ltd/113991115/18724504) | saved page, Oct 2026 |
| A3 | GNB 2S 1100 mAh HV 60C LiPo, XT30 | GNB 1100mAh 2S HV 60C XT30 | 1 | 15.99 | [Rotor Village](https://rotorvillage.ca/gnb-long-range-1100mah-2s-hv-60c-lipo-xt30/) | live page, 5 left |
| A4 | USB-C charger module for 2-cell lithium packs, with balancing | IP2326 module, 2S version, pads VIN GND B+ B- BM | 2 | 6.00 | [No shop confirmed yet](https://robiz.net/en-gb/ip2326) | allowance; link shows the board type |
| A5 | 28 mm speaker, 8 ohm, 2 W, wire leads | Same Sky CMS-28528N-L152 | 1 | 7.26 | [DigiKey](https://www.digikey.com/en/products/detail/cui-devices/CMS-28528N-L152/6137734) | live page, 5.04 USD converted |
| A6 | XIAO ESP32S3, no camera | Seeed 113991114 | 1 | 11.96 | [DigiKey](https://www.digikey.ca/en/products/detail/seeed-technology-co-ltd/113991114/19285530) | saved page, Oct 2026 |
| A7 | MPU-6050 balance sensor module | GY-521 | 2 | 4.88 | [Polar Parts](https://polarparts.ca/categories/sensors) | live page |
| A10 | MAX98357A amplifier module, 7 pins | MAX98357A | 1 | 10.19 | [Polar Parts](https://polarparts.ca/products/max98357a-i2s-3w-class-d-amplifier-breakout) | saved page, Dec 2026 |
| A8 | Servo plug housings and crimp pins | Molex 50-37-5033 and 08-70-1040 | 1 | 5.00 | [DigiKey](https://digikey.com/product-detail/en/molex-llc/0050375033/WM18874-ND/280419) | allowance |
| A11 | Cable plugs: one JST XH 5-pin for the charger, two JST PH 8-pin for the head cable, with crimps, or a ready-made 8-wire cable | JST XHP-5, PHR-8 | 1 set | 6.00 | Any | allowance |
| A9 | Screws, inserts, magnets, eye discs, wire, foam tape | sizes in [the table below](#screws-and-small-hardware) | 1 | 25.00 | Any | allowance |
| A13 | Glue suited to ABS | Any | 1 | 5.00 | Any | allowance |
| A14 | Stick-on wheel-balancing weights, 5 g each, at most 26 x 16 x 3 mm | Any | 10 | 0.50 | Any | allowance |
| A15 | Optional: thin rubber sheet, 1 mm thick, at least 100 x 80 mm, with rubber-to-ABS glue or a sticky back | Any | 1 | 5.00 | Any | allowance |

| Cost | CAD |
| --- | --- |
| Items above | 486.83 |
| Sales tax at 12% (British Columbia) | 58.42 |
| Delivery, allowance, with 20 for the servos from abroad | 60.00 |
| 3D printing, about 152 g plus 40 g of test pieces, estimate | 57.00 |
| Bare circuit boards and the parts soldered to them, estimate of 80 to 90 | 85.00 |
| **Planned total** | **747.25** |

Parts soldered to the circuit board are in [pcb/board-parts.csv](pcb/board-parts.csv). Tools are not included: soldering iron, multimeter, small screwdrivers, and a kitchen scale that reads single grams.

## Screws and small hardware

Counts come from the [body with six HD-1910](../mechanical/cad/README.md) and may still change.

| Part | 中文 | Needed | Buy | Used for |
| --- | --- | --- | --- | --- |
| M2x6 self-tapping screw | M2x6 自攻螺丝 | 30 | 45 | 24 for the leg servo cases, 6 for the head and flipper servos |
| M2x5 self-tapping screw | M2x5 自攻螺丝 | 46 | 65 | 40 for the leg servo discs, 6 for the small horn adapters |
| M2x4 screw | M2x4 螺丝 | 3 | 8 | Centre of each small servo horn |
| M2.5x6 screw | M2.5x6 螺丝 | 14 | 25 | Shell, frame and board |
| M2.5 heat-set insert, 3.5 mm long, for a 3.5 mm hole | M2.5 热熔铜螺母 长3.5 | 14 | 25 | Shell, frame and board |
| Round magnet, 6 x 2 mm | 6x2 圆形强磁铁 | 4 | 8 | Belly hatch |
| Clear acrylic disc, 10 mm wide, 1 mm thick | 透明亚克力圆片 10x1 | 2 | 5 | Eye windows |

The screw lengths come from the maker's 3D file. Check them on a real servo before buying.

## What each part is for

| Ref | Purpose | Acceptable substitute |
| --- | --- | --- |
| A1 | Six leg joints, plus one spare | None without a new leg design |
| A12 | One head joint, two flippers, two spares | SC-0090-C013 (dual shaft) only if the frame is changed to suit |
| A2 | Head board with camera and microphone | Older version with OV2640 camera |
| A3 | Main battery | Any 2S pack, 800 to 1100 mAh, XT30, no bigger than 17 x 25 x 60 mm. The shop page also says 11.1 V, which looks like a mistake: it calls the pack 2S, and other shops list it at 7.6 V. Check that the label says **2S, 7.6 V** before connecting it, because a 3-cell pack would destroy the servos |
| A4 | Charges the battery inside the robot from USB-C; one is a spare | Any IP2326 board with a cell-middle (BM) pad, set to 8.4 V and at most 1 A |
| A5 | Voice replies | Any 28 mm, 8 ohm, 1 to 2 W speaker up to 6 mm deep |
| A6 | Body brain, plugged into sockets on the circuit board | A2 fits the same sockets |
| A7 | Balance sensor, plus one spare | None without a firmware change |
| A10 | Drives the speaker | Any MAX98357A module with pins in the order LRC, BCLK, DIN, GAIN, SD, GND, VIN |
| A8 | Join each leg servo's cable to a plug that fits the board, and repair leads | Ready-made 5264 3-pin servo extension leads |
| A11 | Joins the charger and the head to the board | A ready-made cable with the same plugs. Check the wire order before use |
| A9 | Assembly | Same sizes from any shop |
| A13 | Flipper caps, eyes and clear eye discs | Any plastic glue that lists ABS |
| A14 | Balancing the finished robot left and right. Uses up to six; the rest are spare | Any flat weights of the same size |
| A15 | Soles, so turning on hard floors is more predictable | Any rubber, exactly 1 mm thick including a sticky back, because the feet are drawn for that |

## Fit checks

| Check | Result |
| --- | --- |
| Servo voltage | The leg servos accept 4 to 8.4 V, the small ones 4 to 7.4 V. The board must feed them 6 V, never the battery directly |
| Servo current | At 6 V, a stalled HD-1910 wants 1.6 A and a stalled SCS0009 1.0 A. Each side has its own 6 V supply, planned for 3 A in steady use, with room for short peaks up to at least 5.5 A: right leg and flipper on one, left leg, flipper and head on the other. **The firmware must limit torque:** legs to 50%, and to 40% while the flippers push. In simulation each converter then supplies up to about 2.8 A while getting up from the back, within that plan. Shorter spikes are not counted. The one-servo test has to confirm it. As a repair in case the right side is weak, order one spare capacitor, Panasonic EEU-FR1C221, which can be soldered to the empty spot J7 **from underneath, lying flat**. Follow the [board guide](pcb/README.md) for which way round it goes |
| Leg servo plug | AMP 2.0 mm, 3 pins: signal, power, ground. **The board's plugs have the opposite order and another size,** so splice each cable to a 5264 lead. Power backwards destroys the servo. Rough lengths from servo to board: hip roll 12 cm, hip pitch 15 cm, ankle 22 cm. Keep the splices inside the body |
| Small servo plug | 5264-3P. The datasheet gives pin 1 ground, pin 2 power, pin 3 signal. **Which end of a real plug is pin 1 is not confirmed.** Compare a real plug with the board before connecting it |
| Leg servo discs | **Open.** The legs need an output disc on both sides. One seller lists only one, so ask before buying |
| Module mounting | The balance sensor and the amplifier are soldered straight to the board, without sockets, or they hit the flipper servos |
| Servo signal | The servo reads 2 V and above as high, so the ESP32's 3.3 V signal works |
| Weight | About 450 g with rubber soles, give or take 15 g, plus up to 15 g of balancing weights, with 70 mm flippers and a thicker shell for falls. The moves were simulated on this body at 450 g |
| Running time | About 75 minutes of slow walking, or 45 on a cautious estimate, against a target of 30. This uses simulated leg power of 1.2 to 2.5 W, plus our guess of 3.4 to 4.7 W for the boards, camera, Wi-Fi, sound and the other servos. Nothing is measured |
| Charging | About 0.75 to 1 A into the battery, so roughly 1.5 to 2 hours. Use a USB-C supply of 15 W or more. Balancing is weak (20 to 40 mA), so check both cells now and then |
| Battery | High-voltage type, 8.7 V at its limit. The board must accept at least that. Charge to 8.4 V |
| Battery plug | XT30 on the pack, XT30 on the board |
| Weight | Battery is 46 g, 28 g lighter than first planned |
| Board size | 84 x 58 mm, 4 layers, lying flat, with cut corners. The body fits it with about 1 mm to spare |
| Small servo mounting holes | Checked against the maker's 3D model: ears 32.5 mm end to end, 2.0 mm holes 28.5 mm apart, shaft 5.95 mm from the end of the case |
| Speaker | 28.0 mm across, at most 5.2 mm deep. One shop lists the wires as only 28 mm long, so plan to extend them |
| Small servo horns | **Open.** The Polar Parts packing list shows no horns, but the body needs three. [Seeed Studio](https://www.seeedstudio.com/Feetech-SCS0009-Servo-p-6535.html) sells the same servo at 8.99 USD each for ten or more, and [a reseller](https://www.pakronics.com.au/products/feetech-scs0009-ultra-compact-servo-6v-2-3kg-for-amazing-hand-ss100067882) lists three horns and screws with each. Its delivery cost to Canada is not checked |

Servo figures and their sources are in [servo-data.md](servo-data.md).

## Why these servos

| Servo | Long-use rating at 6 V | Simulated walking load on the busiest leg joint, average / worst | Result |
| --- | --- | --- | --- |
| SCS0009 | 0.75 kg·cm | 1.6 / 1.8 | More than twice its rating, and 17 of 20 penguins fell |
| STS3032 | 1.5 kg·cm | 2.0 / 2.4 | Over its rating, and 37 to 40 USD each |
| **HD-1910, chosen for the legs** | 3.0 kg·cm | 1.3 / 2.2 | Under its rating. A walk trained for it stays up |

These loads are for one early walk with realistic gear inertia, and will shift with training. The head and flippers keep the **SCS0009**: in simulation it is strong enough to push the penguin up from the floor, assuming about 1.5 kg·cm at the shaft after gear losses, two thirds of its label.

What the motors can do in simulation, with varied weight, grip and motor strength:

| Move, on the 450 g body | Works within three tries, then walks on |
| --- | --- |
| Get up after a push forwards | 95% |
| Get up after a push to the left or right | 90% and 97% |
| Get up after a push backwards | 87% |
| Get up from lying in any position | 93% |
| Sit down, rest and rise | 94% |
| Backflip | **No.** The best try turned 93 of 360 degrees, with full power and more voltage. Motors would need about four times the speed, twice the strength and far lighter gears |

These come from 200 varied simulated penguins for each move, and 500 for the push backwards, running the robot's own code.

## What is most likely to go wrong

1. **The flipper servos are weaker than their label.** Getting up from the back depends on them, and nobody has published a measured strength. [A 30 minute test](../firmware/tools/small_servo_test/README.md) checks one. In simulation the penguin gets up from its back 97% of the time if the motors are at least as strong as we assumed, and 71% if they are weaker. The fallback is the stronger STS3032 at the two shoulders.
2. **The real leg servo differs from the simulated one.** Its strength comes from other people's measurements, which differ by about a third. **The full order waits for [the one-servo test](../firmware/tools/servo_test/README.md).**
3. **The leg servos overheat.** Walking stays under their rating in simulation. Sitting still doesn't yet: it holds slightly more than the rating, so the motors should go limp once seated. Firmware watches the temperature and stops before a servo gets too hot. A stalled servo on full power can burn, which is one more reason for the torque limit.
4. **The board has a mistake.** The body brain plugs in, and the balance sensor and amplifier are separate modules that can be desoldered. Factories usually make five boards, so there are spares. The board also has solder holes for an outside 6 V converter.
5. **Printed parts don't fit.** Print one hip bracket, one flipper and one shell piece first, and try real servos in them. Use ABS, 25% filled, with the two hip brackets completely filled.
6. **The battery is damaged.** Never run it below about 6.6 V, and stop using it if it swells.
7. **The charger module is the wrong version.** Boards sold under this name differ. Before connecting a battery, check that the output is set to 8.4 V, not 12.6 V, and that the current resistor gives 1 A or less. Never leave it charging unattended.
8. **More than one leg servo fails.** Small servos can't stand in for leg servos, so buy at least one spare leg servo.

## What the firmware must support

This is what the parts need from the software. For what is built so far, and what is untested, see the [firmware guide](../firmware/README.md). The pins below come from the finished [circuit board](pcb/README.md#pins) and match [penguin_config.h](../firmware/shared/include/penguin_config.h). GPIO is the chip's own pin number.

| Part | Connection | How often | Firmware must | Existing code |
| --- | --- | --- | --- | --- |
| Six HD-1910 (A1) and three SCS0009 (A12) | One shared serial line, 1 Mbps, one wire for both directions. Body GPIO 7 sends, 8 receives, 1 switches servo power (high is on) | Write targets and read positions 50 times a second; read load, voltage and temperature about once a second | Give each servo its own ID before assembly, handle both types (the HD-1910 counts 4096 steps per turn and sends the low byte first, the SCS0009 the opposite), write torque limits and gains again after every power-up, log the voltage each servo reports (a fall can push the 6 V line up, and the small servos allow 7.4 V), avoid driving the head hard while a leg is overloaded, discard the echo of its own messages, limit joint angles, keep servo power off until the brain has started, move slowly to standing, go limp if the robot falls or a servo stops answering | [scservo](https://github.com/workloads/scservo) for Arduino and ESP32, GPL-3.0. Neither servo type, nor both on one line, has been tested |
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
