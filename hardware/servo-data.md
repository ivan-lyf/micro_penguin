# Servo data for the simulation

Figures in the first two tables come from datasheets and shop pages read on 2026-12-31. **We have measured none of them.** Peak power is our own estimate: a quarter of stall torque times no-load speed.

| | SCS0009 | STS3032 | HLS3606M (dual shaft) | STS3045 | HD-1910-C001 |
| --- | --- | --- | --- | --- | --- |
| Stall torque at 6 V, kg·cm | 2.3 | 4.5 | 6.0 | 6.0 | 12 |
| Long-use torque at 6 V, kg·cm | 0.75 | 1.5 | 1.5 | 2.0 | 3.0 |
| No-load speed at 6 V, s per 60° | 0.10 | 0.09 | 0.09 | 0.133 | 0.109 |
| Same in rad/s | 10.5 | 11.6 | 11.6 | 7.9 | 9.6 |
| Estimated peak power, W | 0.6 | 1.3 | 1.7 | 1.2 | 2.8 |
| Current at 6 V: no load / rated / stall, A | – / 0.40 / 1.0 | 0.15 / – / 1.2 | 0.15 / 0.35 / 1.3 | 0.12 / – / 1.4 | 0.18 / 0.69 / 1.6 |
| Voltage range | 4 to 7.4 | 4 to 7.4 | 4.5 to 7.4 | 4.8 to 7.4 | 4 to 8.4 |
| Gear ratio | 1:416 | not found | 1:205 | not found | 1:320 |
| Motor | iron core | iron core | not stated on the shop page | not found | coreless |
| Backlash | up to 0.5° | not found | not found | not found | up to 0.5° |
| Weight, g | 13.2 | 20 to 20.6 | 22.7 | 34.8 | 21 |
| Size, mm | 23.2 x 12.1 x 25.25 | 23.2 x 12.1 x 28.5 | 23 x 12 x 27.5 | 36 x 15 x 29.2 | 34 x 20 x 23 |
| Price seen | about 9 USD in a ten-pack | 37 to 40 USD | 50 USD | 40 USD | 25 to 33 USD abroad, 83 to 119 CNY in Chinese build lists |
| Source | [datasheet](https://pages.switch-science.com/comparison/files/feetech/serial-scs/SCS0009_datasheet.pdf) | [shop](https://aifitlab.com/products/feetech-sts3032-servo-motor) | [shop](https://shop.babsco.com/feetech-hls3606m-6kg-constant-force-double-shaft-servo) | [shop](https://aifitlab.com/products/feetech-sts3045-servo-motor) | [datasheet](https://akizukidenshi.com/goodsaffix/HD-1910-C001.pdf), [shop table](https://www.zennixtek.com/products/feetech-hd1910-servo-motor) |

## Stronger candidates for the flippers

Getting up from the back works more often in simulation with flippers at least 25% stronger. These are label figures from Feetech's own pages, read on 2026-12-31. None is measured, and we found no price in China for any of the three.

| | SCS0009 (now) | STS3032 | SCS2304 | SCS0017 |
| --- | --- | --- | --- | --- |
| Stall torque, kg·cm | 2.3 at 6 V | 4.5 at 6 V | 3.2 at 6 V | 6.2 at 7.4 V |
| Weight, g | 13.2 | 20.6 | 17 | 17.7 |
| Size, mm | 23.2 x 12.1 x 25.25 | 23.2 x 12.1 x 28.5 | 23.5 x 8 x 23.4 | 12 x 29.8 x 29.6 |
| Turning range it can report | 300° | 360° | 270° | 210° |
| Enough for the flippers, which swing 285° | Yes | Yes | Just short | No |
| Stall current at 6 V, A | 1.0 | 1.2 | 1.2 | not given |
| Source | [datasheet](https://pages.switch-science.com/comparison/files/feetech/serial-scs/SCS0009_datasheet.pdf) | [shop](https://aifitlab.com/products/feetech-sts3032-servo-motor) | [maker](https://www.feetechrc.com/580399) | [maker](https://www.feetechrc.com/533183) |

The STS3032 is the only one with enough range and the same plug. Two cost about 110 CAD from shops that ship abroad.

## The HD-1910 at other voltages

| | 4.8 V | 6 V | 7.4 V |
| --- | --- | --- | --- |
| Stall torque, kg·cm | 9 | 12 | 15 |
| Long-use torque, kg·cm | 2.2 | 3.0 | 3.7 |
| Speed, s per 60° | 0.137 | 0.109 | 0.088 |
| Rated / stall current, A | 0.50 / 1.2 | 0.69 / 1.6 | 0.90 / 2.0 |
| Estimated peak power, W | 1.8 | 2.8 | 4.4 |

[Feetech's wiki](https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/main/) also lists 10 kg·cm at 6 V in one place, so simulations should try 10 as well as 12.

## Limits the robot adds

- The board supplies 6 V, with 3 A for each leg. Three HD-1910 at stall want 4.8 A. The plan is a torque limit of about 50%, which is about 6 kg·cm each.
- Using the full 12 kg·cm, or 7.4 V, needs a different power supply for the legs. The SCS0009 can't run directly from a full battery.
- The battery is 2 cells, 1100 mAh, and its voltage drops under load.

## What other builders report about the HD-1910

These are notes, not our results.

- Factory gain 32 and damping 40. One group runs [gain 5 and damping 20](https://github.com/thejerrycheng/microduck_replication_feetech/blob/main/docs/SIM2REAL.md), and saw 7.6 to 7.8 V at rest fall to 6.5 to 7.2 V while the legs push.
- Its [stated status](https://github.com/thejerrycheng/microduck_replication_feetech) is that the duck stands, sits and flips on real HD-1910 servos.
- Holding a stalled servo on a full battery can [burn through its case](https://github.com/lumimoon-robotics/microduck-lumi). They keep stall tests under 5 V and 10 seconds.
- Position gain and torque limit [reset at power-off](https://github.com/fanhao375/microduck-replica/blob/master/%E8%B8%A9%E5%9D%91%E8%AE%B0%E5%BD%95.md).

## A measured model of the HD-1910

Feetech published its own bench measurements of this servo at 7.4 V, in the format of [Rhoban's BAM](https://github.com/Rhoban/bam) motor models. The files are in `ftservo-bam` on Gitee, in `bam/params/feetech_hd1910_7_4V/`, under the Apache 2.0 licence. We couldn't open the files. These numbers come from [an article about them](https://duck.whatled.com/learn/bam-official):

| Value (model m6) | Number |
| --- | --- |
| Motor constant kt | 0.564 N·m/A at the output |
| Winding resistance | 2.97 ohm |
| Highest drive | 97% |
| Basic friction | 0.0120 N·m |
| Friction that grows with load | 0.353 from the motor's own torque, 0.043 from outside loads |
| Command delay on their bench | about 1 ms, without our control loop or wiring |
| Drive per radian of error, per unit of gain | 0.163 |
| Gear inertia | in the files, but the article doesn't give it. See the second pair below |

What we work out from these, not measured:

| | 6 V | 7.4 V |
| --- | --- | --- |
| Pushing torque at stall, after friction | about 0.70 N·m (7 kg·cm) | about 0.87 N·m (9 kg·cm) |
| Stiffness at the factory gain of 32 | about 5.9 N·m per radian | about 7.3 N·m per radian |
| Gain for 4 N·m per radian | about 22 | about 17 |

**So the servo may push much less hard than the 12 kg·cm on its label.** This assumes the load friction works against the motor at stall, and that the values hold at 6 V. Simulations should use this model rather than the label.

### A second pair of measurements

[xgoduck_rl](https://github.com/LuwuDynamics/xgoduck_rl) (Apache 2.0) includes two more fits, labelled HLS1910. We treat them as the same servo, which is not confirmed. They run it at a gain of 5.

| Value | Fit 1 | Fit 2 |
| --- | --- | --- |
| Gear inertia at the output, kg·m² | 0.00178 | 0.00161 |
| Motor constant, N·m/A | 0.624 | 0.590 |
| Winding resistance, ohm | 4.91 | 3.87 |
| Basic friction, N·m | 0.0158 | 0.0137 |
| Command delay, ms | 6.0 | 1.5 |

At 6 V these give about 0.74 and 0.89 N·m of motor push at stall **before** gear friction, against 1.11 from Feetech's numbers. Stiffness is about 0.17 times the gain, close to our 0.186. The three fits differ by about a third in strength, so simulations should cover that whole range.

With a 50% torque limit, these fits leave about 0.27 N·m at the joint after friction. That has been enough for walking in simulation, but probably not for a backflip.

## Still unknown

How much our own servos differ from these fits, and the same values for the other four servos. The [one-servo test](../firmware/tools/servo_test/README.md) is made to measure them.
