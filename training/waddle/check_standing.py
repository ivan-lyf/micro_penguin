"""How hard do the hips have to work just to stand? Tries several leg poses on the body draft's weights."""
import mujoco
import numpy as np
import body_draft

RATED = 0.069  # N.m, what the servo can sustain
for roll in (-6, -4, -2, 0, 2, 4, 6):
    m = mujoco.MjModel.from_xml_string(body_draft.xml(h=.0255, mass=.413))
    d, load = mujoco.MjData(m), []
    while d.time < 6:
        r = min(1, d.time) * np.radians(roll)
        d.ctrl[:] = [r, 0, 0, -r, 0, 0]
        mujoco.mj_step(m, d)
        if d.time > 3:
            load.append(d.actuator_force.copy())
    hip = np.sqrt(np.square(load).mean(0))[:2] / RATED
    print(f"hip roll target {roll:+d} deg: roll {hip[0]:.1f}x, pitch {hip[1]:.1f}x of what the servo can sustain")
