"""How often a policy gets up from its back, split by motor strength, and with small changes to the body.

python back.py POLICY [flipper length mm] [leg limit] [flipper strength] [ridge on the back mm] [start]
Every run uses the same 400 penguins, so runs can be compared.
"""
import sys
from dataclasses import replace
from policy import *

name, mm, leg, strong, ridge, kind, body = (sys.argv[1:] + ["70", ".4", "1", "0", "back", ""][len(sys.argv) - 2:])[:7]
torch.set_num_threads(1)
pi, a = load(name); a.flipper, a.leg_limit = float(mm), float(leg); a.body = body or None; FOOT[0] = math.radians(-68)
d = design(a); f = d.flip; d = replace(d, flip=replace(f, stall=f.stall * float(strong), limit=f.limit * float(strong)), ridge=float(ridge) / 1000)
w = World(d, 400, 31337, fixed=kind); w.age[:] = 0; w.goal[:] = 0
strength = w.lim[:, 0] / build(d).actuator_forcerange[0, 1]
ok = []
with torch.no_grad():
    for _ in range(400): w.step(pi(torch.from_numpy(w.obs())).numpy()); ok.append(w.standing())
ok = np.array(ok)[-25:].mean(0) > .9
cut = strength < .95
print(f"{name} flipper {mm} mm, legs {leg}, flippers x{strong}, ridge {ridge} mm, {kind}: {ok.mean():.1%} | strength under 0.95: {ok[cut].mean():.0%} of {cut.sum()} | above: {ok[~cut].mean():.0%}", flush=True)
