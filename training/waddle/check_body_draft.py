"""Test the saved walk and turn on the body draft's weights: about 406 g, centre of mass 83 mm above the floor."""
import numpy as np
import body_draft, waddle_head_flippers as walk, turn_head_flippers as turn
model = lambda **k: body_draft.xml(h=.0255, **k)
walk.xml = turn.xml = model
W, T = np.load("gait_head_flippers.npy"), np.load("turn_head_flippers.npy")
for kg in (.39, .41, .43):
    for grip in (.6, .8, 1.0):
        t, x, *_, = walk.run(W, T=20, mass=kg, mu=grip)
        print(f"{kg*1000:.0f} g grip {grip} walk: {t:4.1f} s, {x*100:.0f} cm")
        for s in (1, -1):
            t, _, yaw, *_ = turn.run(T, s, T=20, mass=kg, mu=grip)
            print(f"{kg*1000:.0f} g grip {grip} turn {'left' if s>0 else 'right'}: {t:4.1f} s, {np.degrees(yaw):.0f} deg")
