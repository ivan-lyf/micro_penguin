# Baby penguin robot: concept design and parts list

**This is the first design, kept for its reasoning.** The leg servos, size, weight and cost have changed since. The current choices are in the [parts list](../hardware/parts-list.md).

Dec 31, 2026

The full version walks, turns, listens, sees and talks back for an estimated 375 CAD, printing included. That is the chosen build. A cheaper build with the same features comes to about 270 CAD, so the 200 CAD target does not cover the full scope. Both stay under the 500 CAD ceiling.

## Three builds compared

|  | Lean | Chosen | Linux on board |
| --- | --- | --- | --- |
| Leg servos | MG90S, no angle report | SCS0009, report angle and load | SCS0009 |
| Brain | Two small ESP32-S3 boards | Two small ESP32-S3 boards | ESP32-S3 plus Radxa Zero 3W |
| Set voice phrases without the PC | Yes | Yes | Yes |
| Free language | Through your PC | Through your PC | Small models only, slow |
| Main drawback | Solder a wire inside every servo | Costs about 100 CAD more | Heavier, uses more power, board was [sold out](https://ameridroid.com/products/radxa-zero-3w) |
| Estimated total | 270 CAD | 375 CAD | 465 CAD |

The extra 100 CAD buys the thing RL needs most: knowing where each joint really is. The Linux board does not earn its cost here, because your PC would still do the free language better.

## What runs where

The penguin can walk and follow set phrases by itself. Open-ended instructions such as “go and look at the red ball” need your PC on the same Wi-Fi.

![What runs where](electronics.png)

On the penguin\
Your PC with NVIDIA GPU · free speech, scene understanding, replies\
Camera, microphone · built onto the head board\
Head board · wake word, set phrases\
Speaker · through a small amplifier\
Balance sensor · tilt and turn rate\
Body board · walking policy, 50 Hz\
Six leg servos · report angle and load\
Wi-Fi\
speed and turn requests

- **Walking:** Trained on your PC in simulation, then copied to the penguin and run there. Microduck works the same way: its policies are [trained separately and run on the robot](https://github.com/pollen-robotics/microduck). Training needs thousands of simulated robots at once, which no small chip can do.
- **Set phrases:** Espressif’s offline recogniser runs on the ESP32-S3 and accepts [up to 300 phrases](https://docs.espressif.com/projects/esp-sr/en/latest/speech_command_recognition/README.html) in English. “Walk forward” or “turn left” fit well. It matches phrases and does not understand new sentences.
- **Seeing without the PC:** A small detector trained for one kind of object runs at [about 7 frames a second](https://github.com/espressif/esp-detection). A general detector takes [several seconds per picture](https://developer.espressif.com/workshops/edge-ai-with-esp32-s3/assignment-6/).
- **Free language and scenes:** The PC turns speech and pictures into simple requests: walk speed and turn rate. The walking policy handles the steps.

**Why two boards.** The camera alone uses [14 pins](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started), and speech recognition takes [about a third of one core](https://docs.espressif.com/projects/esp-sr/en/latest/esp32s3/benchmark/README.html) before video and Wi-Fi. Balance cannot wait its turn. With a second board, a Wi-Fi hiccup cannot make the penguin fall.

## Body, joints and weight

The penguin is 21 cm tall with a 420 g weight limit and three joints per leg.

| Joint, one per leg | What it does |
| --- | --- |
| Hip roll | Rocks the body over one foot so the other lifts |
| Hip pitch | Swings the lifted leg forward |
| Ankle pitch | Keeps the foot level and stops tipping forward or back |

Legs are 45 mm from hip to ankle, hips are 44 mm apart, and the feet are 72 x 42 mm with rounded soles. The body is light blue with a white belly, red feet and black eyes.

| Part | Weight (mostly estimates) |
| --- | --- |
| Six SCS0009 servos | 79 g |
| 1100 mAh battery | [74 g](https://rotorgeeks.com/gnb-2s-1100mah-130c-xt60) |
| Boards and power converter | 38 g |
| Amplifier and speaker | 12 g |
| Wires and screws | 25 g |
| Printed parts | 180 g |
| **Total** | **408 g** |

A moving head and flippers would add about 45 g and 10 CAD. That breaks the limit unless the shell gets lighter, so they wait until it walks.

## Can it walk and turn?

Yes in simulation, up to 420 g on normal indoor grip. These are fixed, repeated motions with no balancing, so a trained policy should do better.

| Test in MuJoCo at 400 g | Result |
| --- | --- |
| Walk for 20 seconds | 73 cm, about 4 cm/s |
| Turn on the spot for 15 seconds | About 155 to 175 degrees, no wheels or twist joint needed |
| Average hip load (RMS) | 0.8 kg·cm |
| Servo stall strength | [2.3 kg·cm](https://aifitlab.com/products/feetech-scs0009-servo-motor) |

- The motion fell at 440 g on normal grip, and on very grippy floor at 360 g and above.
- Hip load is slightly above the servo’s 0.7 kg·cm continuous rating. The hips may run warm on long walks, so firmware should watch their temperature or load.
- The model leaves out gear slack and uses estimated servo friction.

## Battery life

The 1100 mAh battery should last about 25 minutes of non-stop walking, and 30 minutes or more with pauses to listen and look. This assumes about 16 W while walking, and is an estimate until we measure it.

The battery gives 7.4 V and the servos want 6 V, so a buck converter on your PCB steps it down. If all six servos stall at once they could draw about 6 A, more than the 5 A converter allows. Capacitors and a firmware limit should cover this, and it needs a bench test.

## Parts list for the chosen build

Prices are in CAD from seller pages viewed on 2026-12-31. Some were saved copies, so check price and stock before ordering.

| Part | Qty | Cost (CAD) | Source |
| --- | --- | --- | --- |
| Feetech SCS0009 servo, pack of 5 plus 1 | 6 | 127.75 | [Polar Parts](https://polarparts.ca/products/feetech-scs0009-serial-bus-micro-servo-2-3-kg-cm) |
| XIAO ESP32S3 Sense, head board with camera and microphone | 1 | 22.20 | [DigiKey](https://www.digikey.ca/en/products/detail/seeed-technology-co-ltd/113991115/18724504) |
| XIAO ESP32S3, body board | 1 | 11.96 | [DigiKey](https://www.digikey.ca/en/products/detail/seeed-technology-co-ltd/113991114/19285530) |
| MPU-6050 balance sensor | 1 | 4.88 | [Polar Parts](https://polarparts.ca/categories/sensors) |
| XL4015 5 A buck converter | 1 | 8.03 | [Polar Parts](https://polarparts.ca/shop/buck-converters-canada) |
| 2S 1100 mAh LiPo battery | 1 | 22.30 | [Rotorgeeks](https://rotorgeeks.com/gnb-2s-1100mah-130c-xt60) |
| Balance charger | 1 | 13.65 | [Rotorgeeks](https://rotorgeeks.com/batteries-chargers/gnb-4s-850mah-w-xt30?limit=100) |
| MAX98357A amplifier | 1 | 10.19 | [Polar Parts](https://polarparts.ca/products/max98357a-i2s-3w-class-d-amplifier-breakout) |
| Small speaker | 1 | 6.00 | Allowance |
| Capacitors, plugs, switch, screws | 1 set | 20.00 | Allowance |
| BC sales taxes at 12% |  | 29.64 | Estimate on the items above |
| Five custom PCBs, delivered | 1 order | 12.00 | Allowance |
| Delivery from three shops |  | 40.00 | Allowance |
| 3D printing |  | 45.00 | Estimate, see below |
| **Total** |  | **373.60** |  |

- **Lean build:** Swap in eight MG90S servos at [3.50 each](https://polarparts.ca/products/mayatech-mg90s-metal-gear-servo), a larger ESP32-S3 board and op-amps. The total becomes about 270 CAD.
- **Printing:** Richmond Public Library charges [10 cents a gram, 2 dollars per job and 1 dollar an hour](https://www.yourlibrary.ca/launchpad/3d-printing/). The 45 CAD assumes about 220 g with supports, 18 hours and three jobs.
- **Distance sensor, optional:** A VL53L1X is [9.16 CAD](https://polarparts.ca/categories/sensors) and helps it stop before walls.
- **Not included:** Soldering iron, multimeter and spare servos.

## First tests

1. Run both boards together with voice, video and Wi-Fi, and confirm the walking loop never misses a beat.
2. Drive six servos from the battery and watch for voltage dips and heat.
3. Record speech while the servos move. If motor noise drowns it out, the penguin stops to listen.
4. Weigh every part, and slim the shell if the total passes 420 g.

LiPo batteries can catch fire if damaged or overcharged. Use the balance charger, stay nearby while charging, and stop using a swollen pack.
