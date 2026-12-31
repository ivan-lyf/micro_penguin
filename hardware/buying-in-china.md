# Buying the parts inside China

An alternative to the shops in [parts-list.md](parts-list.md), for anyone with a delivery address in mainland China. The parts are the same.

**Draft. Do not order yet.** [One leg servo has to pass its test](../firmware/tools/servo_test/README.md) first, and the changed body has not passed its final checks.

Checked on 2026-12-31. Rates used: [1 CNY = 0.2165 CAD](https://pluang.com/en/tools/currency-converter/cny-cad), 1 USD = 1.4413 CAD. Taobao, Tmall and JD prices could not be read, so most prices here are estimates. Compare them with the live listing before paying.

## What to buy

| Part | Search for | Qty | CNY each | CAD total | Price basis |
| --- | --- | --- | --- | --- | --- |
| Leg servo HD-1910-C001 (also sold as HD1910M), with **both** output discs, screws and cable | 飞特 HD-1910-C001 总线舵机 双轴 | 8 | 83 to 119 | 144 to 206 | Reference prices in three build lists: [83](https://github.com/heranhe/hello-microduck), [118](https://github.com/lumimoon-robotics/microduck-lumi) and [119](https://github.com/kissqy/Microduck-kissqy/blob/main/DUCK-SHOPPING-LIST.en.md) CNY, from autumn 2026. **Not live** |
| Small servo SCS0009 (SC-0090-C001, single shaft) with horns | 飞特 SCS0009 总线舵机 单轴 带舵盘 | 4 | about 75 | 65 | estimate for a small order |
| Cables for the leg servos, 2.0 mm to splice | AMP2.0 3P 舵机线 | 8 | about 1.5 | 3 | reference price in a build list |
| Ready-made 5264 3-pin leads | 5264 3P 端子线 | 10 | about 2 | 4 | estimate |
| Clear eye discs, 10 mm wide, 1 mm thick | 透明亚克力圆片 10x1mm | 5 | about 1 | 1 | estimate |
| XIAO ESP32S3 Sense, with camera | 矽递 Seeed XIAO ESP32S3 Sense 摄像头 | 2 | about 100 | 43 | estimate |
| XIAO ESP32S3, no camera | 矽递 Seeed XIAO ESP32S3 | 1 | about 55 | 12 | estimate |
| Balance sensor GY-521 | GY-521 MPU6050 模块 | 2 | about 10 | 4 | estimate |
| Amplifier MAX98357A, 7 pins | MAX98357A I2S 功放模块 | 1 | about 8 | 2 | estimate |
| Speaker, 28 mm, 8 ohm, 1 to 2 W, up to 6 mm deep | 28mm 喇叭 8欧 2W 带线 | 1 | about 5 | 1 | estimate |
| USB-C charger, 2 cells, with balancing | IP2326 2串 锂电池充电模块 Type-C 均衡 8.4V | 2 | about 8 | 3 | estimate |
| Battery, 2 cells, 1100 mAh, XT30 | GNB 2S 1100mAh HV XT30 | 1 | about 60 | 13 | estimate |
| Screws, inserts, magnets, wire | sizes and Chinese names in [parts-list.md](parts-list.md#screws-and-small-hardware) | 1 set | about 80 | 17 | estimate |
| Cable plugs: JST XH 5-pin, two JST PH 8-pin or a ready-made 8-wire cable, crimps | XH2.54 5P 端子线, PH2.0 8P 双头端子线 | 1 set | about 15 | 3 | estimate |
| Five bare circuit boards, 84 x 58 mm, 4 layers | 嘉立创 PCB打样 四层 | 1 | up to about 90 | 20 | estimate |
| Parts soldered to the board | 立创商城 (LCSC), by the numbers in [board-parts.csv](pcb/board-parts.csv), plus one spare capacitor EEU-FR1C221 | 1 set | about 115 | 25 | estimate |
| 3D printing in ABS, about 152 g, 25% filled, the two hip brackets completely filled | 嘉立创 3D打印 | 1 set | about 170 | 37 | estimate |
| Test pieces, printed first: one hip bracket, one flipper, one shell piece, about 40 g | 嘉立创 3D打印 | 1 set | about 45 | 10 | estimate |
| Glue for ABS | ABS 塑料胶水 | 1 | about 10 | 2 | estimate |
| Stick-on balancing weights, 5 g each, at most 26 x 16 x 3 mm | 汽车轮胎平衡块 粘贴式 5克 | 10 | about 1 | 2 | estimate |
| Optional: rubber sheet for the soles, 1 mm thick in total, at least 100 x 80 mm, sticky back | 橡胶片 1mm 背胶 | 1 | about 10 | 2 | estimate |
| **Total** | | | | **about 410 to 480** | |

The limit is 500 CAD, and most prices are estimates, so check the leg servo price first. It decides whether the plan fits. The list includes two spare leg servos, one spare small servo and a spare head board.

**If the total goes over 500 CAD, drop these first:** the spare head board (about 22 CAD), then one spare leg servo (18 to 26 CAD).

**Don't assume that every shop in China is cheap.** One [web shop](https://www.juxitech.com/products/feetech-hd-1910-c001-serial-bus-servo) asks 223 CNY for the leg servo, about twice the build-list prices. Above about 130 CNY each, the full list no longer fits.

## Spot the wrong version

| Part | Check |
| --- | --- |
| Leg servo | Full code HD-1910-C001. Buy from Feetech's own shop (飞特舵机). Ask whether both output discs, their screws and a cable are in the box |
| Small servo | Full code SC-0090-C001. C013 has two shafts and doesn't fit. The listing must include servo horns (舵盘) for its 20-tooth, 3.95 mm shaft; ordinary SG90 or MG90S horns may not fit |
| XIAO boards | Buy from Seeed's own shop. "Sense" must come with the camera board attached |
| Charger | Needs a pad marked BM for the middle of the battery. Must be the 2-cell version, 8.4 V, not 12.6 V. The current must be 1 A or less |
| Amplifier | Pins in the order LRC, BCLK, DIN, GAIN, SD, GND, VIN |
| Battery | At most 17 x 25 x 60 mm, XT30 plug, separate 3-pin balance plug. The printed label must show voltage and capacity |
| Chips for the board | Buy from LCSC, not from unknown market sellers, to avoid fake power chips. Two power chips look almost the same: TPS54531DDAR (C50605) goes in U2 and U3, TPS54331DR in U1. Keep their bags labelled |

## Board and printing

- **Board:** JLC, known in China as 嘉立创, gives [two free coupons a month](https://www.jlc.com/portal/server_guide_65083.html), each for five boards of up to 6 layers and at most 10 x 10 cm. This board is 84 x 58 mm. A new account may only get the coupon for boards drawn in its own EasyEDA program, so plan to pay. The rules don't say whether foreign accounts qualify.
- **Two board parts need a substitute at LCSC,** both approved in [board-parts.csv](pcb/board-parts.csv): coil SRP7028A-8R2M (C2041815), and switch MSK12C02 (C431540 or C431541). Buy two or three spare switches. Only about 75 of the coil were in stock when checked, so look again before ordering.
- **Factory soldering:** estimated at 60 to 75 USD before parts, so it isn't in this plan.
- **Printing:** ask for ABS, because the body was checked for falls in that material. JLC lists PLA in more than ten colours, from [about 2 CNY per piece](https://www.jlc-3dp.cn/technicalColumnsDetails/61834.html), accurate to 0.3 mm. Some gaps in the body are that small, so print the test pieces first and try real servos in them.

## Test everything before the return window closes

1. **Servos:** connect one at a time. Each should answer, report its position, and move smoothly both ways without grinding. Fit the disc or horn on each. All new servos usually have the same number, so two at once will clash.
2. **XIAO boards:** plug into USB, load a test program, and check Wi-Fi, camera and microphone.
3. **Balance sensor and amplifier:** read a tilt angle, and play a sound.
4. **Charger:** before connecting a battery, check that it is set for 2 cells, and measure the output with a multimeter. It must not go above 8.4 V.
5. **Battery:** no swelling, and both cells within 0.05 V of each other.
6. **Servo plugs:** the leg servo and the board have different plugs and the opposite wire order. Before connecting a splice, check with a multimeter that ground goes to the pin marked GND and power to the middle. Power backwards destroys the servo.
7. **Board:** compare it with the drawing, and check with a multimeter that power and ground aren't connected.
8. **Printed parts:** push a real servo of each kind and the battery into their places.

## Carrying the battery by air

Loose lithium batteries go in hand luggage only, with the plug taped or the battery in its own bag. This one is about 8.4 Wh, well below the 100 Wh limit in [published airline rules](https://pages.ctrip.com/flight/h5/hybrid/booking/content/battery-rule.html). Check with the airline as well.
