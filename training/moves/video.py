"""Films the penguin walking, sitting, rising and getting up after being pushed over.

python video.py MOVES_POLICY OUT.mp4      One simulated penguin, one take. Walking uses training/rl's policy.
"""
import math, sys
import imageio
import mujoco
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont

from robot import build
from policy import ACT, HERE, TICK, World, design, load
from penguin_rl.policy_file import Policy

WALK = HERE.parent / "rl" / "policies" / "walk-hd1910.bin"
LEG = list(range(6))
W, H = 800, 600


def font(size):
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/System/Library/Fonts/Helvetica.ttc"):
        try: return ImageFont.truetype(f, size)
        except OSError: pass
    return ImageFont.load_default(size)


class Film:
    def __init__(self, model, path):
        self.m, self.d, self.out = model, mujoco.MjData(model), imageio.get_writer(path, fps=25, macro_block_size=8, quality=8)
        self.r, self.cam = mujoco.Renderer(model, H, W), mujoco.MjvCamera()
        self.cam.distance, self.cam.elevation, self.cam.azimuth, self.look = .62, -12, 215, None
        self.side = 215
        # Hide nothing: these are the simplified contact shapes from the 3D design. Give them the chosen colours.
        for g in range(model.ngeom):
            body = model.body(model.geom_bodyid[g]).name
            if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and (body in ("torso", "head") or "flipper" in body or "hip" in body): model.geom_rgba[g] = [.55, .78, .95, 1]
        model.light_castshadow[:] = 0; model.vis.quality.offsamples = 2
        self.big, self.small = font(34), font(20)

    def frame(self, state, title, note=""):
        self.d.qpos[:] = state[1:1 + self.m.nq]
        mujoco.mj_forward(self.m, self.d)
        p = np.array([*self.d.qpos[:2], .08])
        self.look = p if self.look is None else self.look + .08 * (p - self.look)
        self.cam.lookat[:] = self.look
        w, x, y, z = self.d.qpos[3:7]       # swing round slowly to keep its face in view
        if 1 - 2 * (x * x + y * y) > .9:
            want = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))) + self.side
            self.cam.azimuth += .03 * ((want - self.cam.azimuth + 180) % 360 - 180)
        self.r.update_scene(self.d, self.cam)
        img = Image.fromarray(self.r.render()); g = ImageDraw.Draw(img)
        g.rectangle([0, 0, W, 86 if note else 56], fill=(24, 34, 48))
        g.text((20, 8), title, font=self.big, fill="white")
        if note: g.text((20, 54), note, font=self.small, fill=(200, 215, 230))
        self.out.append_data(np.asarray(img))


class Walker:
    """The walk from training/rl, seeing exactly the 29 inputs it was trained on."""
    def __init__(self, w):
        self.p, self.w = Policy.load(WALK), w
        self.start()

    def start(self):
        self.last, self.phase = np.zeros(6), 0.0

    def tick(self, speed, turn):
        w, p = self.w, self.p
        down, gyro, j, jv = w.seen
        on = float(speed != 0 or turn != 0)
        c = 2 * math.pi * self.phase * on
        o = np.concatenate([gyro[0], down[0], [speed, turn, on], j[0, :6] - p.default_pose, jv[0, :6], self.last, [math.sin(c), math.cos(c)]])
        self.phase = (self.phase + p.gait_hz * TICK) % 1.0 if on else 0.0
        self.last = p(o.astype(np.float32))
        lr, lp, la, rr, rp, ra = np.clip(p.default_pose + p.action_scale * self.last, *np.radians([[-20, -30, -30] * 2, [20, 30, 30] * 2]))
        x = max(0, rr - lr - math.radians(1)) / 2
        lr, rr, t = lr + x, rr - x, math.radians(30)
        la -= lp + la - np.clip(lp + la, -t, t); ra -= rp + ra - np.clip(rp + ra, -t, t)
        want = w.target.copy(); want[0, LEG] = [lr, lp, la, rr, rp, ra]; want[0, 6:] = 0
        w.act[:] = 0
        w.drive(w.target + np.clip(want - w.target, -.2, .2))


@torch.no_grad()
def main(name, path, out_seed=3):
    pi, args = load(name)
    w = World(design(args), 1, out_seed, fixed="stand", noise=False)
    walk, film, k = Walker(w), Film(build(w.d, face=True), path), 0

    # Begin standing. The rounded soles tip over within a second if nothing balances, so start balancing at once.
    w.S[:] = 0; w.S[0, 3:5] = .0640, 1; w.S[0, 1 + w.qa] = w.stand; w.target[:] = w.last_target[:] = w.stand; w.seen = w.look()

    def show(title, note):
        nonlocal k
        if k % 2 == 0: film.frame(w.S[0], title, note)
        k += 1

    def moves(goal, seconds, title, note=""):
        w.goal[:], steady = goal, 0
        for t in range(round(seconds / TICK)):
            w.step(pi(torch.from_numpy(w.obs())).numpy()); show(title, note)
            steady = steady + 1 if goal == 0 and w.standing()[0] else 0
            if steady > 50: break

    def go(speed, turn, seconds, title, note=""):
        for _ in range(round(seconds / TICK)): 
            walk.tick(speed, turn); show(title, note)
            if w.seen[0][0, 2] > -.6: raise SystemExit(f"Fell while: {title}. Not a film to show.")

    def shove(axis, v, spin):
        """A sudden push at the top of the body, in the penguin's own directions."""
        q = w.S[0, 4:8]; yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2]**2 + q[3]**2))
        a = yaw + axis
        w.S[0, 1 + w.nq:3 + w.nq] += [v * math.cos(a), v * math.sin(a)]
        w.S[0, 1 + w.nq + 3:1 + w.nq + 6] += [-spin * math.sin(axis), spin * math.cos(axis), 0]
        w.seen = w.look()

    real = "Simulation. Body from the 3D design, planned motors"
    walk.start(); go(0, 0, 1, "Standing", real)
    go(.08, 0, 5, "Walking", real); go(0, .5, 3, "Turning", real); go(0, 0, 1, "Standing", real)
    moves(1, 3, "Sitting down", real); moves(0, 5, "Rising from sitting", real)
    result = {"rise": bool(w.standing()[0])}
    for label, axis, spin in (("Pushed onto its front", 0, 7), ("Pushed onto its back", math.pi, 7), ("Pushed onto its side", math.pi / 2, 7)):
        shove(axis, .35, spin)
        # As on the robot: motors off while it falls, until it has lain still for a second.
        m = w.models[0]; g, h = m.actuator_gainprm.copy(), m.actuator_biasprm.copy()
        m.actuator_gainprm[:] = 0; m.actuator_biasprm[:] = 0; calm = 0
        for i in range(250):
            w.push[:] = 0; w.drive(w.target.copy()); w.push[:] = 0
            calm = calm + 1 if np.abs(w.seen[1]).max() < .3 and i > 25 else 0
            show(label if i < 50 else "Motors off until it lies still", real)
            if calm > 50: break
        m.actuator_gainprm[:] = g; m.actuator_biasprm[:] = h
        result[label + ", fell"] = bool(-w.seen[0][0, 2] < .6)
        w.act[:] = 0; w.target[:] = np.clip(w.S[:, 1 + w.qa], w.lo, w.hi); w.target[:, 6] = 0
        moves(0, 5, "Getting up", real); result[label] = bool(w.standing()[0])
    walk.start(); go(0, 0, .6, "Walking on", real); go(.08, 0, 3, "Walking on", real)
    result["walks on"] = bool(w.standing()[0] or -w.seen[0][0, 2] > .9)
    flips(film)
    film.out.close(); print(result)


def flips(film):
    """The backflip, slowed down 5 times. First with the planned motors, then with ones that don't exist at this size."""
    import flip
    from dataclasses import replace
    from robot import Design, hd1910
    from search import STAND, Bench
    for f, volts, limit, sp, tq, ine, title, note in (
            ("flip-planned", 6, .5, 1, 1, 1, "Backflip attempt, planned motors", "Slowed 5x. Best jump found: it only topples over"),
            ("flip-imaginary", 6.5, 1, 4, 2, .1, "Backflip, IMAGINARY motors", "Slowed 5x. 4x as fast, 2x as strong. No such motor found")):
        d = Design(leg=flip.stronger(volts, limit, sp, tq, ine))
        b, z = Bench(d, dt=.002), np.load(HERE / "seeds" / f"{f}.npz")
        s0 = b.settle("stand", seconds=.2)
        S = b.run(s0, b.controls(z["poses"][None], z["T"][None], STAND, 1.0, 60))[0]
        film.look, film.side = None, 270; film.cam.azimuth = 270
        for i in range(0, min(len(S), 640), 4): film.frame(S[i], title, note)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
