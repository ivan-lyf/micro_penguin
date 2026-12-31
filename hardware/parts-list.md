# Parts list

**Draft. Do not order yet.** The circuit board and the printed body still have to pass their fit checks against these parts.

Everything together is planned at about **499 CAD**, including tax, delivery, printing, spares and the circuit board. The limit is 500 CAD, so there is no room for a surprise yet. If the board or delivery costs more, cut in this order: buy the charger (A4) locally to skip its delivery, drop to seven servos (one spare, about 22 CAD less), then drop the second A2 (about 25 CAD less).

Prices are in CAD and were looked up on 2026-12-31. "Live page" means the current shop page was read. "Saved page" means an older copy was read, so check it again. The same list is in [parts.csv](parts.csv).

## What to buy

| Ref | Part | Part number | Qty | Each | Supplier | Price basis |
| --- | --- | --- | --- | --- | --- | --- |
| A1 | Feetech SCS0009 smart servo, pack of 10 | SCS0009 (SC-0090-C001) | 1 | 178.75 | [Polar Parts](https://polarparts.ca/products/feetech-scs0009-serial-bus-micro-servo-2-3-kg-cm) | live page |
| A2 | XIAO ESP32S3 Sense | Seeed 113991115 | 2 | 22.20 | [DigiKey](https://www.digikey.ca/en/products/detail/seeed-technology-co-ltd/113991115/18724504) | saved page, Oct 2026 |
| A3 | GNB 2S 1100 mAh HV 60C LiPo, XT30 | GNB 1100mAh 2S HV 60C XT30 | 1 | 15.99 | [Rotor Village](https://rotorvillage.ca/gnb-long-range-1100mah-2s-hv-60c-lipo-xt30/) | live page, 5 left |
| A4 | HotRC B3 balance charger | HotRC B3 10W | 1 | 13.65 | [Rotorgeeks](https://rotorgeeks.com/hotrc-b3-10w-2s-3s-ac-balance-charger) | live page |
| A5 | 28 mm speaker, 8 ohm, 2 W, wire leads | Same Sky CMS-28528N-L152 | 1 | 7.26 | [DigiKey](https://www.digikey.com/en/products/detail/cui-devices/CMS-28528N-L152/6137734) | live page, 5.04 USD converted |
| A6 | XL4015 5 A step-down module | XL4015 | 1 | 8.03 | [Polar Parts](https://polarparts.ca/shop/buck-converters-canada) | live page |
| A7 | MPU-6050 balance sensor module | GY-521 | 1 | 4.88 | [Polar Parts](https://polarparts.ca/categories/sensors) | live page |
| A8 | Servo plug housings and crimp pins | Molex 50-37-5033 and 08-70-1040 | 1 | 5.00 | [DigiKey](https://digikey.com/product-detail/en/molex-llc/0050375033/WM18874-ND/280419) | allowance |
| A9 | Screws, inserts, wire, foam tape | sizes to come from the body design | 1 | 25.00 | Any | allowance |

| Cost | CAD |
| --- | --- |
| Items above | 302.96 |
| Sales tax at 12% (British Columbia) | 36.36 |
| Delivery from four shops, allowance | 55.00 |
| 3D printing, estimate | 45.00 |
| Finished circuit boards delivered, limit | 60.00 |
| **Planned total** | **499.32** |

Parts soldered to the circuit board get their own list in the board's folder. Tools are not included: soldering iron, multimeter, small screwdrivers.

## What each part is for

| Ref | Purpose | Acceptable substitute |
| --- | --- | --- |
| A1 | Six leg joints, four spares | SC-0090-C013 (dual shaft) only if the frame is changed to suit |
| A2 | Head board with camera and microphone; the second is a spare for either brain | Older version with OV2640 camera |
| A3 | Main battery | Any 2S pack, 800 to 1100 mAh, XT30, no bigger than 17 x 25 x 60 mm |
| A4 | Charges the battery through its balance plug | Any 2S LiPo balance charger with a JST-XH socket and 4.2 V per cell |
| A5 | Voice replies | Any 28 mm, 8 ohm, 1 to 2 W speaker up to 6 mm deep |
| A6 | Spare: replaces the board's servo converter if it fails | Any 6 V step-down module, 5 A or more, that accepts 9 V input |
| A7 | Spare: replaces the board's balance sensor if it fails | None without a firmware change |
| A8 | Repair or lengthen servo leads | Ready-made 5264 3-pin servo extension leads |
| A9 | Assembly | Same sizes from any shop |

## Fit checks

| Check | Result |
| --- | --- |
| Servo voltage | Servos accept 4 to 7.4 V. The board must feed them 6 V, never the battery directly |
| Servo current | 1.0 A each at stall, so 6 A if all six stall. The board converter is specified for this. The spare XL4015 is only 5 A, so use it with a firmware limit on effort |
| Servo plug | 5264-3P: pin 1 ground, pin 2 power, pin 3 signal. Board side is Molex 5267 header 22-03-5035, 2.50 mm pitch. Pin 1 direction is being confirmed by the board design |
| Servo signal | The servo reads 2 V and above as high, so the ESP32's 3.3 V signal works |
| Battery | High-voltage type, 8.7 V at its limit. The board must accept at least that. Charge to 8.4 V |
| Battery plug | XT30 on the pack, XT30 on the board |
| Weight | Battery is 46 g, 28 g lighter than first planned |
| Board size | 64 x 58 mm, lying flat. Being checked by the body design |
| Servo mounting holes | **Not confirmed.** Check against the maker's 3D model before printing |

Servo figures come from the [Feetech SCS0009 datasheet](https://pages.switch-science.com/comparison/files/feetech/serial-scs/SCS0009_datasheet.pdf).

## What is most likely to go wrong

1. **Servos wear out.** The maker's life test is 50,000 cycles at one fifth of full strength. At the simulated walking pace that is roughly 8 hours of walking, and the hips work harder than the test. The pack of ten leaves four spares. Train in simulation and save the real robot for testing.
2. **The hips overheat.** Simulated hip load is slightly above the servo's continuous rating. Firmware must read temperature and rest the robot before the 70 °C cut-out.
3. **The board has a mistake.** The brain, servo converter and balance sensor each need a plug-in way around them, using A2, A6 and A7.
4. **Printed parts don't fit.** Print one hip joint first and try a real servo in it before printing the rest.
5. **The battery is damaged.** Never run it below about 6.6 V, and stop using it if it swells.

## What the firmware must support

Pin numbers will be filled in from the finished circuit diagram.

| Part | Connection | How often | Firmware must | Existing code |
| --- | --- | --- | --- | --- |
| Six leg servos (A1) | One shared serial line, 1 Mbps, one wire for both directions | Write targets and read positions 50 times a second; read load, voltage and temperature about once a second | Give each servo its own ID before assembly, limit joint angles, start with motors relaxed, move slowly to standing, go limp if the robot falls or a servo stops answering | [scservo](https://github.com/workloads/scservo) for Arduino and ESP32, GPL-3.0. Its support for this exact servo still needs a test |
| Balance sensor on the board, or A7 | I2C | At least 200 times a second | Measure its resting offset at start-up while still, and combine its readings into a tilt angle | Common open drivers; depends on the final chip |
| Walking policy | Runs on the body chip | 50 times a second, highest priority | Read sensors, run the network, send joint targets. Stop safely if a cycle is missed repeatedly | ESP-DL or a small hand-written network |
| Battery voltage | Analog input through a resistor divider | About 10 times a second, averaged | Warn at 7.0 V, sit down and switch the servos off at 6.6 V | ESP-IDF ADC driver |
| Link between head and body | Serial | Requests about 10 times a second | Accept only speed and turn requests, and stop walking if messages stop for half a second | Simple custom messages with a checksum |
| Camera on A2 | Built into the head board | 5 to 10 pictures a second | Send pictures over Wi-Fi and drop old ones instead of queueing | Espressif esp32-camera |
| Microphone on A2 | Built into the head board | Continuous, 16 kHz | Listen for the wake word, then match set phrases. Ignore sound while the speaker plays | Espressif ESP-SR |
| Speaker (A5) and its amplifier | I2S digital audio | When talking | Stay muted at start-up and between replies | ESP-IDF I2S driver |
| Wi-Fi to the PC | Built into the head board | Continuous when available | Reconnect by itself, and keep set phrases working without it | ESP-IDF |
| Charger, battery, converter, screws | None | | No firmware needed | |

**What must run together.** The body chip only balances and walks. Everything slow or unpredictable, meaning sound, pictures and Wi-Fi, runs on the head board. If the head board crashes, the penguin must stop and stay standing.
