# The software on the penguin

**Nothing here has run on a real chip yet.** It builds for both chips, and the walking and safety code passes its tests on a computer against a simulated penguin. See [what is untested](#what-is-untested) before you power anything.

## How it works

The penguin has two small computers, so that a busy or crashed head can't make it fall over.

**The body chip** does the same four things 50 times a second:

1. Read the angle of each leg motor.
2. Ask the balance sensor which way is up. It has a gyro, which is quick but drifts, and an accelerometer, which is steady but shaky. The code trusts the gyro from moment to moment and lets the accelerometer slowly correct it.
3. Decide where each leg should go next. This is done by the *policy*, a small network of numbers learned in simulation. Until you load one, a simple built-in waddle is used.
4. Check that everything is safe, then send all the new angles in one message.

**The head chip** listens, looks and chirps. It sends the body short orders such as "walk forward slowly" ten times a second. If those orders stop, the body stops walking and stands still.

| What it can do without a PC | How |
| --- | --- |
| Wake up when called | Say "Hi, ESP". A name of its own needs a model made by Espressif |
| Understand set phrases | The list is at the top of [brain.cpp](shared/src/brain.cpp) |
| Follow a person, or a red ball | A small person detector, and a search for a red blob |
| Answer | Chirps, and 16 short [spoken lines](head/voice/lines.txt) |
| Turn its head, wave and flap | Alongside walking |

## How it stays safe

| If this happens | The penguin does this |
| --- | --- |
| It switches on | Motors stay off until it is asked to stand up |
| The balance sensor's direction was never checked | It refuses to stand |
| It falls | Motors off within about 0.1 s of passing 50° |
| A leg motor stops answering | All motors off |
| A leg strains | Head and flippers hold still. After 0.5 s it stops walking, after 1.5 s motors off |
| A leg gets warm | At 50 °C it says it doesn't feel so good. At 55 °C it stops walking. At 60 °C it asks to be held and lets go after 15 s. At 68 °C motors off at once. It has to cool to 45 °C before it stands again |
| A leg works too hard for too long | The same warning and rest, from the average effort over about 30 s, before the heat shows. `status` prints it: 1.0 is what the motor can keep up for long |
| The head or a flipper is blocked or hot | Only that motor goes limp, for 10 s |
| The battery gets low | Warns at 7.0 V. At 6.6 V it stands, chirps for 20 s, then motors off. At 6.2 V motors off at once |

**It can't sit down by itself.** With its motors off, it tipped over from every pose tried in simulation, because its soles are rounded. When it chirps a warning, take hold of it. To stand up, it needs you to hold it upright until it chirps again. The body design includes a [separate stand](../mechanical/cad/README.md#stand) to put it on when it is off.

## Folders

| Folder | What is inside |
| --- | --- |
| [shared/include/penguin_config.h](shared/include/penguin_config.h) | **Every pin, motor number and limit, in one file** |
| [shared/](shared/) | The decisions: balance, walking, safety, behaviour. Also the tests |
| [body/](body/), [head/](head/) | The program for each chip |
| [tools/](tools/) | Checks a policy file, packs voice recordings, and the PC's end of the Wi-Fi link |

## Build it

Install [ESP-IDF 5.5](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32s3/get-started/index.html), the chip maker's free tools. These commands assume it is in `~/esp/esp-idf`. Run this first in each new terminal:

```bash
. ~/esp/esp-idf/export.sh
```

Then, with the body chip's module connected by USB:

```bash
cd firmware/body && idf.py build flash monitor
```

Do the same in `firmware/head` for the head chip. Its first build downloads the speech and camera libraries. To leave the monitor, press Ctrl and `]`.

## First steps with real parts

The pins in the config file come from the circuit board's schematic, but no board has been made yet. **Compare them with the board first.** Keep the battery unplugged when a step doesn't need the motors.

1. **Number the motors, one at a time.** They all arrive with the same number. Plug in one, type `scan`, then `setid 1 2` to change 1 into 2. Numbers 1 to 6 are the left hip roll, left hip pitch, left ankle, then the same on the right. 7 is the head, 8 the left flipper, 9 the right.
2. **Check the balance sensor. This is required.** Type `tiltcheck` and follow the steps: lay it flat, lift the front, then lift its left side. The penguin refuses to stand until this has passed once, because a sensor facing the wrong way would make it throw itself over. If it says the direction is wrong, compare the arrows on the sensor with [the board guide](../hardware/pcb/README.md) and correct `kImuMount`. Do it again if you ever replace the sensor.
3. **Check directions.** Turn each joint by hand and watch `status`. If an angle goes the wrong way, change that motor's `dir` in the config file. A positive hip roll moves either foot to the penguin's left. A positive hip pitch swings the foot backwards. A positive ankle angle points the toes down. A positive head turn is to the left, and a positive flipper lifts forward.
4. **Set the zero.** Hold everything straight, type `zero`, and copy the printed trims into the config file.
5. **Check the leg range.** The software stops at 20° for hip roll and 30° for hip pitch and ankles, which is as far as the body has been checked on the computer. It also keeps the feet from touching each other or the body. Move each leg by hand and lower the limits in the config file if anything touches.
6. **Test with the legs in the air**, then on the floor with a hand around it. Type `stand`, then `walk 0.05 0 5`. Type `rest` to finish.

**Which motors?** The program is set for six Feetech HD-1910 in the legs and three small SCS0009 for the head and flippers, all on one wire. This is not decided for good. To go back to nine SCS0009, change the one line `#define PENGUIN_LEG_SERVO` in the config file. `scan` names each motor it finds, and warns if a number belongs to the wrong kind. The penguin refuses to stand until every leg motor has confirmed its settings.

**Settings of the leg motors.** Both are provisional until [one motor has been tested](tools/servo_test/README.md). They sit in `kHd1910` in the config file, and are sent again each time the motors get power:

| Setting | Now | Why |
| --- | --- | --- |
| Gain, 1 to 254 | 24, factory 32 | How hard it pushes back when off target. 24 should give the stiffness the walk was trained for. `gain 1 20` tries a value on motor 1 until its power goes off |
| Drive limit | 40% | Three stalled leg motors at full drive would ask for more than the board's 6 V supply can give |

The motors' addresses come from [Pollen Robotics' SCS0009 driver](https://github.com/pollen-robotics/rustypot/blob/develop/src/servo/feetech/scs0009.rs), the [table for the SCS0009's family](https://docs.waveshare.com/Memory_Map_Explanation/SC_Servo_Memory_Map_Explanation), and for the HD-1910 [a tool with a table read from a real one](https://github.com/Juxi-Technology/FT-ServoController-web) and [builders' notes](../hardware/servo-data.md). The two kinds send two-byte numbers in opposite orders.

On the head chip, `say walk forward` acts as if it had heard the phrase.

## Load a trained walk

The walk has its own area in the body chip's memory, so you don't need to rebuild:

```bash
esptool.py --chip esp32s3 write_flash 0x210000 policy.bin
```

**A new walk is for simulation only until it is cleared.** The chip refuses it and uses the built-in gait. The simulator test below reports whether a walk is fit for a real robot. Only then mark it with `python firmware/tools/policy_file.py clear policy.bin` before loading it. It has to stay up and stay calm at five different delays, cover at least 50 cm in 20 s, and make at least half of the turn it is told to, both ways.

No walk is cleared yet, because no real motor has been measured. `walk-hd1910.bin` is the trial walk for the body from the 3D design with HD-1910 leg motors. It walks well in the test below, but on a floor that grips a turning foot strongly, it turns a little too slowly to be cleared at three of the five delays.

### Correct the balance

The trained walk falls easily if the weight sits a few millimetres off centre, so correct that before you use it.

- **Sideways:** move the battery or add a small weight until both feet carry the same load.
- **Front to back:** type `balance 1` if the weight sits 1 mm too far forward, or `balance -1` if it sits too far back. The whole body then leans a little to make up for it. The setting is kept when the power is off, works up to 6 mm, and only affects the trained walk. There is no good way to measure the error yet, so try 1 mm steps while you hold the penguin loosely.

In simulation, 21 of 400 varied penguins fell within 12 seconds as built, 8 with only the front-to-back setting, 12 with only the weight moved sideways, and 2 with both.

Once a cleared walk is loaded, `status` says "using the trained policy". The layout is in [policy-format.md](shared/policy-format.md).

## Change its voice

The penguin has a free computer voice, described in [head/voice](head/voice/README.md). To use your own, record each line in [lines.txt](head/voice/lines.txt) as a `.wav` with that name, such as `hello.wav`, then run:

```bash
uv run --no-project --with numpy firmware/tools/make_voice.py recordings firmware/head/voice/voice.bin
```

Build and flash the head again afterwards. A line without a recording stays a chirp. Only share recordings you have the right to share: the Mac's built-in voices are not allowed in a public project.

## Optional: link a PC

Run `python firmware/tools/pc_link.py` on the PC, then type `pc <wifi name> <password> <PC's address>` on the head chip. You can then drive the penguin and ask for pictures. Speech it heard but didn't understand is sent to the PC and saved there. Free conversation is not built yet.

The link has **no password and no encryption**, and the Wi-Fi password is stored readable on the chip. Use it only on a home network you trust. `pc off` removes the details.

## Run the tests

You need CMake and a C++ compiler, plus [uv](https://docs.astral.sh/uv/) for the simulator.

```bash
cmake -S firmware/shared -B build && cmake --build build && ./build/unit_tests
```

```bash
uv run --no-project --python 3.13 --with 'mujoco~=3.11.0,numpy' firmware/shared/test/sim_test.py build
```

To test another trained walk, add the path of its `.bin` file to the end of that command. Add `small` to test the earlier plan with nine SCS0009. There, 65 of 66 pass: `walk-v3` can fall when it gets many quick changes of order.

The second one runs the robot's own code on the simulated penguin: walking, turning, a push, a fall, a flat battery and a lost motor. It includes 48 penguins that each differ in weight, grip, delay, and motor strength, stiffness and friction.

## What is untested

| Part | State |
| --- | --- |
| Walking, balance and safety decisions | Tested in simulation only |
| Spoken lines | The packed recordings unpack correctly on a computer. Never played through the real speaker |
| Built-in waddle | Stays up in simulation, but is slow (5 to 8 cm in 20 s) and drifts to one side. It is a stand-in for the trained walk |
| The trained walk | Walks 5 cm/s forward or backward in simulation, and usually stays up if its balance is corrected. Not cleared for a real robot. The gyro corrects how far it turns, but on a floor that grips a turning foot strongly it still turns at about half the speed it is told, or less if the floor is slippery too. Nobody has measured how easily a real foot spins |
| Talking to the HD-1910 | Tested with made-up messages only. The addresses come from other people's notes |
| Delay from reading the sensors to moving the motors | Unknown, and it matters a lot. `status` shows the part inside the chip. The motor's own part has to be measured |
| Heat | The warnings follow made-up temperatures correctly. How fast a real motor heats up is unknown, so watch `status` closely on the first walks |
| Motor messages | Match the published format. The register list is for this motor family, not this exact motor, so try one motor first |
| Timing, balance sensor, battery reading | Only compiled |
| Microphone, speaker, camera, wake word, phrases, person finding | Only compiled. How well they hear next to the motors is unknown |
| Both chips' memory with everything running | Unknown. The head program fills 96% of its area |
| Wi-Fi link | The PC side passed a test on one computer. The penguin's side is only compiled |
