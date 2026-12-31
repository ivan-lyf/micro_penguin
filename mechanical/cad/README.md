# Buildable body, with HD-1910 servos in the legs

**Not ready to print, and the servo is not confirmed yet.** This is a computer model. Nothing has been printed or tested. Legs, flippers and shell openings may still change for standing up, sitting and a backflip. The version for nine small servos is in [small-servo/](small-servo/).

![Front and side view](penguin_hd1910.png)

## What it is

| | |
| --- | --- |
| Leg servos | Six Feetech HD-1910-C001. The hip pitch servo sits in the hip and points up |
| Head and flipper servos | Three Feetech SCS0009 |
| Height | about 216 mm with the tuft, 6 mm taller than before |
| Printed parts | about 152 g in ABS, assuming 25% fill in the thick parts |
| Whole robot | about 450 g with rubber soles, give or take 15 g. This counts 22 g per leg servo and 25 g for wires and screws |
| Collisions | None between parts at rest |

## Sizes and weights for simulation

Millimetres and grams. Heights are from the hip roll axis, up is plus. "Forward" is towards the beak.

| Size | Value |
| --- | --- |
| Between the two hips | 44, unchanged |
| Hip to ankle | 45, unchanged |
| Ankle axis above the floor | 18.5, unchanged |
| Hip roll and hip pitch axes | cross at the same point, 63.5 above the floor, unchanged |
| Foot | 72 long, 42 wide, middle 6 forward of the ankle, unchanged |
| Upper body and head | 6 higher above the hips than before |

| Part, standing straight, with its share of wires and screws | Weight | Balance point: height | Balance point: forward |
| --- | --- | --- | --- |
| Trunk, with hip roll and flipper servos, battery and boards | 216 | +28.5 | -3.3 |
| Head, with its servo, speaker and head board | 71 | +90.0 | 10.2 |
| Each flipper | 9.6 | +25.4 | 0 |
| Each hip bracket, with hip pitch servo | 26.7 | +7.9 | -0.8 |
| Each shin, with ankle servo | 29.0 | -34.3 | 0 |
| Each foot, with rubber sole | 16.5 | -54.2 | 7.4 |

The whole robot balances about 85 mm above the floor and 0.5 mm forward of the ankles. 

**For the simulation, use [sim/body.json](sim/).** It has every moving part's shape, weight, balance point and inertia, with wires and screws shared out, in the [format the training reads](../../training/rl/docs/body-file.md). Contact shapes are simplified, but the soles keep their curve, and toes stop at the belly within about 2 degrees of where the real shapes stop. Nothing has been weighed: each part says whether its weight comes from a datasheet, a shop listing, a guess or the 3D model. Make it again after every design change.

## How far the joints can move

Degrees. The first column of numbers fits the model as drawn, with a gap of at least about 0.5 mm. The last column is a rough limit after redesign.

| Joint | As drawn | What stops it | Possible with changes |
| --- | --- | --- | --- |
| Hip pitch, foot forward | 75 | The belly edge, then the battery holder | 80 with a slightly bigger opening, if the hip roll stays within about 10 |
| Hip pitch, foot back | 30 at any roll, 35 with the leg straight | The hip roll servo behind the leg | Hardly more, unless that servo moves |
| Hip roll | 20 each way, 25 also clears | Feet, and the shell with a wider swing | Not studied further |
| Ankle | 45 each way | The opening in the foot | Roughly 60 by cutting the opening longer. Not modelled |
| Hip pitch plus ankle | Toes towards the belly: 70. Heel towards the back: 55 | Toes tuck into two hollows in the belly with about 1.5 mm to spare, and touch at about 74. The battery is still almost 8 mm away | So with the leg lifted to 75, the toes must point down at least 5 |
| Both legs inward, added together | 1 | The feet are 2 apart | More only with narrower feet or wider hips |
| Flippers, front to back | From 105 back to 180 forward and up, about 1 mm clear | The servo's own range | Flippers cannot move sideways |
| Head, left and right | 45 | Seam shape | |

The hip pitch servo's own bracket leaves room for the shin from -60 to 110. The flipper tip reaches about 70 mm from the shoulder. The flippers are solid arms, and each hub turns inside a thick ring in the shell, so the small servo does not carry the load alone. That ring has not been load tested. The shoulder is 118 mm above the floor when standing.

## Rubber soles

The feet are drawn for a rubber sheet, 1 mm thick, glued under each sole. The printed sole is 1 mm higher to make room, so the foot has the same height and curve with the rubber on. Without it, the robot stands 1 mm lower and the soles are smoother. Cut each piece to the foot's outline, about 72 x 42 mm, and press it on without wrinkles.

## Fitting the flippers: 40 degrees forward

The flippers use 280 of the servo's 300 degrees, from 100 back to 180 forward and up. That only fits if **the servo's middle position is where the flipper points 40 degrees forward from hanging straight down**.

1. Before fitting anything, power the servo and send the firmware command `middle left` or `middle right`. It holds the servo in the middle while you work.
2. Push the servo horn on. Its teeth allow a position only every 18 degrees, so pick the one that brings the horn's arm closest to upright.
3. Two adapters are planned, with the arm's pocket turned 9 degrees between them. Use the one that brings the flipper closest to 40 degrees forward. That keeps the error within about 5 degrees, and there are only 10 to spare at each end.
4. Drop the adapter into the flipper. **It has one flat side, so it goes in only one way.** The same shape fits left and right, turned over.
5. Store the small remaining error with `flipperfix left 3`, using your own side and angle. Then run `flippercheck`, which moves slowly to both ends and stops if something blocks it. Getting up is refused until that check has passed.

The flat side can't stop the horn from going onto the servo at a wrong tooth, so step 2 matters. The pocket for the arm is drawn once a real horn has been measured. Until then the adapters are blanks.

## Balancing left and right

In simulation, weight a few millimetres off centre caused most of the remaining falls. The firmware can correct front to back, but not sideways, so do this once the robot is complete.

Inside each side wall is a low frame, 26 x 16 mm, for stick-on weights such as 5 g wheel-balancing weights. Reach it from below or through the belly hatch.

1. Put a kitchen scale under one foot, and something exactly as high under the other. Send the firmware command `straight`, which holds the legs straight without balancing. Stand the robot on both, and steady it with a finger without lifting. Write down the weight. Then do the same for the other foot.
2. If one foot carries more, add 5 g inside the wall on the **other** side. A difference of 20 g means the balance is about 1 mm off.
3. Measure again. Each 5 g weight changes the difference by about 12 g, and moves the balance by about 0.6 mm. Stop when the feet are within about 6 g of each other.

Three 5 g weights in one frame correct about 1.7 mm. Keep the stack at most 9 mm thick, so the legs clear it by almost 3 mm. If more is needed, look for a heavy part or cable bundle that sits off centre first. The design itself is about 0.3 mm off, towards the penguin's right.

## Strength, on paper

Simple beam sums on the model, for ABS. ABS prints break at roughly 30 to 40 MPa along the layers and clearly less across them, so how a part is laid down in the printer matters. **Nothing has been load tested.** Loads come from the simulated moves.

| Part | Load used | Highest stress |
| --- | --- | --- |
| Flipper, bending | 13 N on the tip, three times the robot's weight | about 9 MPa. Print it lying flat |
| Flipper hub, thin part around the servo disc | the same | about 10 MPa from bending, more with twist. Its cap must be glued in |
| Hip bracket, back plate | 40 N on one foot. Getting up in simulation stays below 21 N in 95% of tries, though very short spikes can be missed | about 20 MPa. The weakest leg part, so print it with its back plate flat on the bed, completely filled |
| Shell | a hard knock on one point | Not reliable to calculate. Body thickened from 0.8 to 1.2 mm and head to 1.0 mm |

**Falls.** Tipping over from standing with the motors off, the top of the head lands at about 1.5 m/s in simulation, like a drop from 11 cm. The simulated push on the body peaks at 26 N, but that floor is slightly soft. A rough worst case, a rigid floor touching the shell at one point, gives 150 to 300 N for a moment. That is more than the printed shell can take on paper, and a thicker wall hardly helps because it is also stiffer. Real shells flex and spread the load, so only a test can settle it. Until then:

- Drop-test one shell piece first: load it to about 300 g and drop it from 11 cm onto a hard floor, on its roundest spot.
- Practise falling and getting up on a foam mat about 10 mm thick.
- If the test piece cracks, add soft bumpers where it lands rather than more plastic.

The flipper at 26 N, twice the load in the table, reaches about 20 MPa on paper.

A backflip landing has not been worked out. Test one hip bracket, one flipper and one shell piece before printing everything.

## The leg servo

Measured in the maker's file `HD-1910-C001-20260902.stp`: case 34 x 20 x 23 mm, shaft 9.5 from the near end, a 16 mm output disc on both sides, 29 across the discs, eight 1.6 mm holes on a 12 mm circle in each disc, and four 1.6 mm case holes 30 x 16 apart on each face.

**The legs use both discs.** One seller lists only one, so a real servo has to confirm this before the leg parts are final. If the second disc is missing, the plan is to carry that side of the hip pitch and ankle joints on a small bearing, on a pin fixed in line with the shaft. That is an idea only, not modelled yet. The hip roll servos need just the front disc.

## The main board in the body

Checked against the finished board layout (revision A), using boxes for its tall parts. The plug heights are allowances, not measurements.

| What | Result |
| --- | --- |
| Tall parts and upright plugs | Nothing collides. The tightest gap is about 1 mm, between the head servo's plug and the left flipper servo |
| Head cable | Comes down through the front window of the neck bridge, right above its plug |
| Leg servo plugs | Room from the board edge to the shell, on each side: 6 to 8 mm at the back plug, about 11 mm at the middle one, 12 mm at the front one. A fitted plug should stick out about 3 to 5 mm (estimate). **Plug in the back pair before the board goes into the body.** The other two pairs should have room to plug in afterwards |
| Brain's USB port, for programming | 15 x 10 mm opening in the back |
| Power switch | A small printed slider in the back moves the board's own switch. The switch lever only sticks out about 0.9 mm, so the slider's fork may need a small adjustment after a test print |

The board's left edge, seen from above with its back edge at the top, is on the penguin's **right**.

## Stand

`limits.py` also makes a separate stand (`stand.stl`, about 50 g) that holds the body by its lower edge.

## Still to settle

- Ivan's choice of servo, and one real servo of each kind to measure.
- The travel needed to stand up, sit and backflip.
- Whether the camera's short cable reaches the eye. Each eye has a seat for a clear disc, 10 mm across and 1 mm thick. The camera looks through the right one.
- Whether the body survives real falls. See "Strength, on paper" above: only sums so far, and a hard floor looks risky.
- Where the leg wires run, with their splices.

## Rebuild it

```
pip install numpy scikit-image trimesh scipy pillow bpy
mkdir out
python penguin_fit.py 0.8 out
python limits.py 0.9 out
python export_sim.py 0.8 out sim
python fit_render.py out /full/path/picture.png front 0 900 1150 40
```

The first number is the detail in mm. `penguin_fit.py` writes one STL per piece and `fit.json`. `limits.py` writes the travel and the stand. `export_sim.py` writes the simulation files. In the render command, `front` can also be `cut` or `explode`.
