# Buildable body, first draft

**Not ready to print.** This draft checks that the real parts fit inside the penguin and that nothing hits when it moves. The parts are plain boxes, and there are no screw posts, clips or cable paths yet.

![The look next to the buildable draft](penguin_buildable.png)
![What goes where](penguin_inside.png)

## What the draft shows

| Check | Result |
| --- | --- |
| Printed parts | 21 pieces, about 163 g |
| Whole robot | about 406 g, limit 420 g (estimate) |
| Largest piece | 122 x 121 x 86 mm, the body shell |
| Hips 44 mm apart | Fit, with about 10 mm between the two hip brackets |
| Legs, 20° sideways and 30° forward and back | Clear, tightest gap 0.7 mm at the hip servos |
| Head, 45° left and right | Turns without touching the body |
| Flippers, 60° back to straight up | Clear, tightest gap 0.2 mm when straight up |
| Main board, 84 x 58 mm | Fits, 1.1 mm from the shell at the corners. It can't get wider |

## Still to settle

- The mounting ears on the servos are a guess (32.5 mm end to end), and so is the shaft position. Both need the maker's 3D model.
- The feet are only 2 mm apart, so both legs can't tilt inward at once. The walking software needs to respect that.
- One eye needs a clear or smoked window, because the camera sits behind it.
- Gaps under 1 mm need opening up, or a test print first.

## Rebuild it

Sizes are at the top of `penguin_fit.py`. Change them, then run:

```
pip install numpy scikit-image trimesh scipy pillow bpy
mkdir out
python penguin_fit.py 0.8 out
python fit_render.py out /full/path/picture.png front 0 900 1150 40
```

The first script writes one STL per piece and a report, `fit.json`. In the render command, `front` can also be `cut` or `explode`, and the next number is the viewing angle.
