# Baby penguin robot: concept design and parts list

Dec 31, 2026

The baby penguin fits the budget at about 160 CAD, or about 170 CAD with a tilting head and flapping flippers. It gets there with six simple hobby servos in the legs. Smart servos that report their own angle, as Microduck’s do, would push it to about 260 CAD. Totals include estimated tax and delivery, and leave out 3D printing.

|  | Penguin | Microduck |
| --- | --- | --- |
| Height | 21 cm | 25 cm |
| Weight | 360 g limit | about 800 g |
| Servos | 6, or 9 with extras | 15 |
| Brain | ESP32-S3 microcontroller | RK3566 Linux board |
| Cost | about 160 CAD in parts | 399 USD |

Idea to take away: weight drives everything. A lighter robot needs less torque, so cheaper servos, a smaller battery, and less weight again.

## Body and joints

Three joints per leg are enough to waddle. The first guess for this project was 8 to 10 servos, but a penguin can skip the knees and hip twist because it lifts its feet by rocking sideways.

| Joint, one per leg | What it does |
| --- | --- |
| Hip roll | Rocks the body over one foot so the other lifts |
| Hip pitch | Swings the lifted leg forward |
| Ankle pitch | Keeps the foot level and stops tipping forward or back |

- **Legs:** 45 mm from hip to ankle, with the hips only 44 mm apart. Close hips cut the sideways torque.
- **Feet:** 72 x 42 mm with slightly rounded soles, so the penguin rolls onto each foot.
- **Body:** about 10 cm wide. The battery sits low, because a low centre of mass falls more slowly.

| Part | Weight budget (estimate) |
| --- | --- |
| Six leg servos | 84 g |
| Battery | 32 g |
| Boards and power converter | 35 g |
| Wires and screws | 25 g |
| Printed body and legs | 184 g |
| **Total** | **360 g** |

The extras add about 45 g. If you fit them, the printed body has to lose the same amount.

## Servo choice and torque

The MG90S is strong enough for a 360 g penguin, with little to spare for extra weight. It stalls at [2.2 kg·cm at 6 V](https://bc-robotics.com/shop/micro-servo-high-torque-metal-gear/), the most it can push before it stops.

**Hand check.** Standing on one foot, the hip holds up everything except that leg: about 0.31 kg, 2.2 cm to the side. That is 0.31 x 2.2 = 0.7 kg·cm, a third of stall.

**Simulation check.** A physics model in MuJoCo waddled for 20 seconds and moved 62 cm, about 3 cm/s.

| Joint | Average load (RMS) | Near-peak load (99th percentile) |
| --- | --- | --- |
| Hip roll | 0.7 kg·cm | 1.5 kg·cm |
| Hip pitch | 0.9 kg·cm | 2.0 kg·cm |
| Ankle pitch | 0.4 kg·cm | 1.0 kg·cm |

- It still walked with servos at 60% of their rated strength, and fell at 45%.
- With the same fixed motion it fell at 420 g and above on normal floor grip, and on very grippy floor at 360 g. A fixed motion cannot react, which is the job of the trained policy.
- The model has no gear slack and uses estimated servo friction. It shows the layout can work, not that the real robot will.
- Without a hip twist joint, turning has to come from uneven steps. That is untested.

| Servo | Price each | Verdict |
| --- | --- | --- |
| MG90S hobby servo | [3.50 CAD](https://polarparts.ca/products/mayatech-mg90s-metal-gear-servo) | Chosen. Strong enough, but does not report its angle |
| Feetech SCS0009 smart servo | [31.60 CAD, or 96.15 for five](https://polarparts.ca/products/feetech-scs0009-serial-bus-micro-servo-2-3-kg-cm) | Similar strength, reports angle and load, takes the total to about 260 CAD |
| Feetech HD-1910, used in Microduck replicas | [29 USD](https://aifitlab.com/products/feetech-hd1910-servo-motor) | Far stronger than needed, about 250 CAD for six |

**What the cheap servo costs you.** Training works best when the robot knows its real joint angles. Each MG90S has a small angle sensor inside, so we solder a wire to it and read it ourselves. Reading it directly [makes servos twitch](https://hackaday.io/project/205079-tny-360-high-speed-closed-loop-quadruped-platform/log/247361-the-twitchy-leg-syndrome-and-the-op-amp-solution), so an op-amp buffer sits in between. If that proves too fiddly, the policy can run on the tilt sensor and its own past commands.

## Electronics and power

One small microcontroller does everything, which saves the cost and weight of a Linux computer.

![Electronics block diagram](electronics.png)

2S LiPo battery · 7.4 V, 550 mAh\
Your power PCB · switch, 6 V buck, 5 V feed\
Optional servos · head tilt, two flippers\
MPU-6050 IMU · tilt and turn rate\
ESP32-S3 · runs the walking policy\
Six leg servos · three per leg\
Joint angle taps · op-amp buffers into the ADC

- **Brain, ESP32-S3:** The walking policy is a small neural network of roughly 10,000 numbers. Running it 50 times a second is about half a million multiplications, a light load for this chip. Training happens on a computer beforehand, not on the robot.
- **Balance sensor, MPU-6050:** It measures tilt and turn rate, like your inner ear. It is an old part, but cheap and well documented.
- **Battery, 2S LiPo:** Two cells in series give 7.4 V. The servos want 6 V, so a buck converter steps it down efficiently.
- **Run time:** Expect roughly 10 to 15 minutes, assuming the servos average 2 A. This is an estimate until we measure it.
- **Your PCB:** It joins the parts: power switch, buck converter, servo plugs, op-amp buffers, and sockets for the ESP32 and IMU. Buying those two as ready-made boards keeps soldering easy and avoids assembly fees.
- **Weak spot:** All six servos stalling at once could exceed the 5 A converter. Large capacitors and a firmware limit on sudden moves should cover this, and it needs a bench test.

## Parts list

The walking penguin comes to about 160 CAD, leaving about 40 CAD spare. Prices are in CAD from seller pages viewed on 2026-12-31. Some of those pages were saved copies, so check stock and price before ordering.

| Part | Qty | Cost (CAD) | Basis |
| --- | --- | --- | --- |
| MG90S 180° servo, two are spares | 8 | 28.00 | [Polar Parts](https://polarparts.ca/products/mayatech-mg90s-metal-gear-servo) |
| ESP32-S3-DevKitC-1 | 1 | 15.87 | [Polar Parts](https://polarparts.ca/shop/esp32-boards-canada) |
| MPU-6050 module | 1 | 4.88 | [Polar Parts](https://polarparts.ca/categories/sensors) |
| XL4015 5 A buck converter | 1 | 8.03 | [Polar Parts](https://polarparts.ca/shop/buck-converters-canada) |
| Tattu 2S 550 mAh battery | 1 | 13.47 | [Rotorgeeks](https://rotorgeeks.com/batteries-chargers/gnb-4s-850mah-w-xt30?limit=100) |
| HotRC B3 balance charger | 1 | 13.65 | [Rotorgeeks](https://rotorgeeks.com/batteries-chargers/gnb-4s-850mah-w-xt30?limit=100) |
| Op-amps, capacitors, plugs, switch, screws | 1 set | 25.00 | Allowance |
| Five custom PCBs, delivered | 1 order | 12.00 | Allowance, see below |
| Delivery from the two shops |  | 25.00 | Allowance |
| BC sales taxes at 12% |  | 13.07 | Estimate, shop items only |
| **Total** |  | **158.97** |  |

- **PCB:** In June 2025, a Canadian buyer paid [1.50 USD shipping on an order of about 10 CAD](https://forum.kicad.info/t/alternatives-to-jlcpcb-or-pcbway-for-canadian-hobbyist/61624?page=2) from JLCPCB. Staying under [20 CAD](https://jlcpcb.com/help/article/customs,-duties-and-taxes) also avoids import tax.
- **Faster servos:** [BC Robotics](https://bc-robotics.com/shop/micro-servo-high-torque-metal-gear/) sells the MG90S for 7.95 CAD and ships from Canada. Polar Parts ships from overseas suppliers. Switching adds about 40 CAD and uses up the spare budget.

### Optional extras

| Extra | Servos | Added cost with tax (CAD) | Why it is easy |
| --- | --- | --- | --- |
| Head tilt | 1 MG90S | about 4 | The head turns close to its own centre of mass |
| Flapping flippers | 2 SG90 | about 6 | Flippers weigh only a few grams |
| **Both** | **3** | **about 10** | **Total becomes about 170 CAD** |

## Assumptions and first tests

The parts list assumes you already have a soldering iron, a multimeter, a USB cable and a computer for training. A basic iron and multimeter would come out of the 40 CAD spare.

1. **Test one servo first.** Solder in the angle wire and op-amp, then check that it reads cleanly without twitching.
2. **Test the power.** Run six servos together from the battery and watch for voltage dips and heat.
3. **Weigh everything.** If the total passes 360 g, slim the printed body before adding extras.
4. **Train for the real world.** Vary weight, floor grip, servo strength and gear slack in simulation, so the policy copes with cheap parts.

LiPo batteries can catch fire if damaged or overcharged. Use the balance charger, stay nearby while charging, and stop using a swollen pack.
