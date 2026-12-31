# The earlier body, for nine small servos

**Kept so it can be restored.** The current body, with six stronger HD-1910 servos in the legs, is one folder up. Everything below describes the older version.

**Not ready to print.** The servos in this draft are the real size, measured in the maker's 3D file. The servo horns are still missing, and nothing has been test printed.

![The look next to the buildable draft](penguin_buildable.png)
![What goes where](penguin_inside.png)

## What the draft shows

| Check | Result |
| --- | --- |
| Printed parts | 33 pieces, about 169 g in PLA |
| Whole robot | about 411 g, limit 420 g (estimate, with 25 g allowed for wires and screws) |
| Hips 44 mm apart | Fit, with about 9 mm between the two hip brackets |
| Legs, 20° sideways and 30° forward and back | Clear, tightest gap 0.7 mm, next to the hip servos and the charger |
| Head, 45° left and right | Clear, 0.3 mm gap at the neck |
| Flippers, 60° back to straight up | Clear, tightest gap 0.3 mm |
| Main board, 84 x 58 mm | Fits, about 1 mm from the shell at the corners. It can't get wider |

These are checks on a computer model with about 0.8 mm detail. They don't replace a test print.

## How far the joints can move

Checked on the model in 5° steps. The walking software has to stay inside these.

| Movement | Safe range, each way |
| --- | --- |
| Hip roll (leg sideways) | 20° |
| Hip pitch (leg forward and back) | 30° |
| Ankle | 30° |
| Hip pitch and ankle added together | 30°, or the foot can hit the lower edge of the body |
| Both legs tilting inward, added together | 1°, because the feet are only 2 mm apart |

Leaning both legs the same way is fine. For example, one leg 10° inward needs the other at least 9° outward.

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

The penguin tips over when its motors are off, because its soles are rounded. `limits.py` also makes a separate stand that holds the body by its lower edge, so the legs carry nothing. It uses about 50 g of plastic and adds no weight to the robot.

## The servo (Feetech SCS0009)

| Measurement | mm |
| --- | --- |
| Case | 23.3 x 12.1 x 25.6 |
| Ears, end to end and thickness | 32.5 and 1.6 |
| Screw holes | 2.0 across, 28.5 apart |
| Shaft centre to the near end of the case | 5.95 |
| Shaft tip above the case | 2.9 |

## Pieces

| Piece | How many | Grams each | Size, mm |
| --- | --- | --- | --- |
| Head | 1 | 22.4 | 115 x 102 x 71 |
| Face plate | 1 | 2.8 | 75 x 22 x 53 |
| Beak | 1 | 4.0 | 37 x 34 x 28 |
| Eyes | 2 | 0.8 | 17 x 11 x 17 |
| Head tuft | 1 | 1.4 | 37 x 13 x 19 |
| Body shell | 1 | 25.3 | 122 x 121 x 77 |
| Belly hatch | 1 | 5.5 | 79 x 18 x 64 |
| Flippers | 2 | 4.2 | 35 x 29 x 58 |
| Flipper caps | 2 | 0.3 | 10 x 12 x 12 |
| Leg, main half | 2 | 11.2 | 21 x 28 x 73 |
| Leg, cover half | 2 | 2.8 | 7 x 28 x 73 |
| Feet | 2 | 13.7 | 43 x 73 x 30 |
| Hip brackets | 2 | 4.9 | 36 x 28 x 17 |
| Inner frame | 1 | 15.5 | 80 x 79 x 41 |
| Neck bridge | 1 | 9.2 | 85 x 92 x 17 |
| Head frame | 1 | 6.2 | 111 x 54 x 27 |
| Horn adapters | 9 | 0.2 | 12 x 12 x 2 |
| Switch slider | 1 | 0.4 | 13 x 15 x 7 |

## How it goes together

- Each servo is held by two M2 screws through its ears.
- Each leg opens like a clamshell, so both of its servos can be fitted.
- Every joint has a small printed adapter between the servo horn and the body. When a real horn has been measured, only the adapter changes.
- The other side of each hip and ankle turns on a small bearing.
- The frame with the board and battery drops into the body from above, and the neck bridge closes it. Plug the two back leg servos into the board first; with those plugs fitted, about 1 mm is left at the tightest point on the way in.
- Lead the head servo's wires towards the middle, away from the flipper servo.
- The speaker (28 mm round, up to 6 mm deep) clips behind the beak, so the sound comes out of the mouth.
- The belly hatch has a tab at the top and magnets at the bottom, so the battery can be replaced.

## Still to settle

- The size of the real servo horns.
- How long a servo plug is once it sits in the board's sideways sockets. See the table above for the room.
- A clear window for the camera eye, and whether the camera's short cable reaches it. The camera sits in the back of the eye, and its board is clipped just behind.
- The shell is only 0.8 mm thick to save weight. A test print has to show whether that is strong enough.
- One printed hip joint with a real servo, before printing the rest.

## Rebuild it

Sizes are at the top of `penguin_fit.py`. Change them, then run:

```
pip install numpy scikit-image trimesh scipy pillow bpy
mkdir out
python penguin_fit.py 0.8 out
python fit_render.py out /full/path/picture.png front 0 900 1150 40
```

`python limits.py 0.9 out` checks the joint limits and writes `stand.stl`.

The first script writes one STL per piece and a report, `fit.json`. In the render command, `front` can also be `cut` or `explode`, and the next number is the viewing angle.
