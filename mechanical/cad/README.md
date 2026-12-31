# Buildable body, second draft

**Not ready to print.** The servos in this draft are the real size, measured in the maker's 3D file. The servo horns, the openings for the main board and the mounts for the speaker and head board are still missing.

![The look next to the buildable draft](penguin_buildable.png)
![What goes where](penguin_inside.png)

## What the draft shows

| Check | Result |
| --- | --- |
| Printed parts | 32 pieces, about 172 g in PLA |
| Whole robot | about 415 g, limit 420 g (estimate, with 25 g allowed for wires and screws) |
| Hips 44 mm apart | Fit, with about 9 mm between the two hip brackets |
| Legs, 20° sideways and 30° forward and back | Clear, tightest gap 0.7 mm, next to the hip servos and the charger |
| Head, 45° left and right | Clear, 0.3 mm gap at the neck |
| Flippers, 60° back to straight up | Clear, tightest gap 0.3 mm |
| Main board, 84 x 58 mm | Fits, about 1 mm from the shell at the corners. It can't get wider |

These are checks on a computer model with about 0.8 mm detail. They don't replace a test print.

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
| Head | 1 | 24.8 | 115 x 102 x 72 |
| Face plate | 1 | 3.1 | 75 x 23 x 53 |
| Beak | 1 | 3.0 | 37 x 19 x 28 |
| Eyes | 2 | 0.8 | 17 x 11 x 17 |
| Head tuft | 1 | 1.4 | 37 x 13 x 19 |
| Body shell | 1 | 28.9 | 122 x 121 x 86 |
| Belly hatch | 1 | 7.2 | 79 x 22 x 77 |
| Flippers | 2 | 4.2 | 35 x 29 x 58 |
| Flipper caps | 2 | 0.3 | 10 x 12 x 12 |
| Leg, main half | 2 | 11.2 | 21 x 28 x 73 |
| Leg, cover half | 2 | 2.8 | 7 x 28 x 73 |
| Feet | 2 | 12.2 | 43 x 73 x 30 |
| Hip brackets | 2 | 4.9 | 36 x 28 x 17 |
| Inner frame | 1 | 15.5 | 80 x 79 x 41 |
| Neck bridge | 1 | 9.2 | 85 x 92 x 17 |
| Head frame | 1 | 4.1 | 111 x 35 x 7 |
| Horn adapters | 9 | 0.2 | 12 x 12 x 2 |

## How it goes together

- Each servo is held by two M2 screws through its ears.
- Each leg opens like a clamshell, so both of its servos can be fitted.
- Every joint has a small printed adapter between the servo horn and the body. When a real horn has been measured, only the adapter changes.
- The other side of each hip and ankle turns on a small bearing.
- The frame with the board and battery drops into the body from above, and the neck bridge closes it.
- The belly hatch has a tab at the top and magnets at the bottom, so the battery can be replaced.

## Still to settle

- The size of the real servo horns.
- Openings for the main board's USB port and switch, once the board layout is done.
- Mounts for the speaker and the head board, and a clear window for the camera eye.
- The feet are only 2 mm apart, so both legs can't tilt inward at once. The walking software needs to respect that.
- One printed hip joint with a real servo, before printing the rest.

## Rebuild it

Sizes are at the top of `penguin_fit.py`. Change them, then run:

```
pip install numpy scikit-image trimesh scipy pillow bpy
mkdir out
python penguin_fit.py 0.8 out
python fit_render.py out /full/path/picture.png front 0 900 1150 40
```

The first script writes one STL per piece and a report, `fit.json`. In the render command, `front` can also be `cut` or `explode`, and the next number is the viewing angle.
