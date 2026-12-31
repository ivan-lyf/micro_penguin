import copy

import mujoco
import numpy as np
import pytest
import torch

from penguin_rl import config, engines
from penguin_rl import model as pm
from penguin_rl.deploy import Rehearsal
from penguin_rl.env import ACT_DIM, OBS_DIM, PenguinEnv, keep_clear, mirror_act, mirror_obs
from penguin_rl.policy_file import Policy


@pytest.fixture(scope="module")
def cfg():
    return config.load()


def quiet(cfg):
    """No randomness, for exact comparisons."""
    cfg = copy.deepcopy(cfg)
    for k, v in cfg["randomize"].items():
        cfg["randomize"][k] = [1.0, 1.0] if k.endswith("scale") else [0.8, 0.8] if k == "floor_grip" else 0.0
    cfg["randomize"]["floor_twist"] = [0.005, 0.005]
    cfg["randomize"]["push_every"] = 1e9
    return cfg


def zero_policy(cfg, bias=0.0):
    c = cfg["control"]
    std = np.ones(OBS_DIM, np.float32)
    return Policy([(np.zeros((6, OBS_DIM)), np.full(6, bias))], 0 * std, std, np.radians(c["action_scale"] * 2),
                  np.radians(c["default_pose"] * 2), c["gait_hz"])


def test_weight_and_joint_order(cfg):
    m = pm.build_model(cfg)
    assert m.body_subtreemass[1] == pytest.approx(cfg["body"]["total_mass"])
    names = pm.EXTRA_JOINTS + pm.LEG_JOINTS
    assert [m.joint(i + 1).name for i in range(9)] == names  # order in the simulator's state
    assert [m.actuator(i).name for i in range(9)] == pm.LEG_JOINTS + pm.EXTRA_JOINTS  # order of the motors
    assert m.joint("left_hip_roll").qposadr[0] == 10


def test_sensor_layout(cfg):
    m = pm.build_model(cfg)
    start = {m.sensor(i).name: m.sensor(i).adr[0] for i in range(m.nsensor)}
    assert (start["gyro"], start["left_contact"], start["left_sole_pos"], start["left_sole_vel"]) == (0, 3, 5, 8)
    assert (start["right_sole_pos"], start["right_sole_vel"], start["left_hip_roll_torque"]) == (11, 14, 17)


def test_mirror_twice_is_the_original():
    obs, act = torch.randn(50, OBS_DIM), torch.randn(50, ACT_DIM)
    obs[:, 8] = (obs[:, 8] > 0).float()
    assert torch.allclose(mirror_obs(mirror_obs(obs)), obs)
    assert torch.allclose(mirror_act(mirror_act(act)), act)


def test_mirrored_penguin_makes_the_mirrored_move(cfg):
    """Physics check of the left-right swap, signs included."""
    c = quiet(cfg)
    e = engines.CpuEngine([pm.build_model(c), pm.build_model(c)])
    q0 = torch.tensor(e.models[0].qpos0).float()
    e.qpos[:] = q0
    act = torch.tensor([0.5, 0.3, -0.4, 0.1, -0.2, 0.3]) * 0.3
    ctrl = torch.zeros(2, 25, 9)
    ctrl[0, :, :6], ctrl[1, :, :6] = act, mirror_act(act)
    e.step(ctrl)
    legs = e.qpos[:, 10:16]
    assert torch.allclose(mirror_act(legs[0]), legs[1], atol=1e-3)
    assert e.qpos[0, 1] == pytest.approx(-e.qpos[1, 1].item(), abs=1e-3)
    assert e.qpos[0, 0] == pytest.approx(e.qpos[1, 0].item(), abs=1e-3)


def test_training_and_rehearsal_agree(cfg):
    """Two separately written versions must build the same 29 numbers."""
    c = quiet(cfg)
    e = engines.CpuEngine([pm.build_model(c)])
    env = PenguinEnv(c, e, noise=False, pushes=False, commands=torch.tensor([[0.05, 0.2]]))
    policy = zero_policy(c, 0.2)
    sim = Rehearsal(c, policy, physics_hz=c["control"]["physics_hz"], delay=0, move_extras=False, noise=False)
    # Start both from the same state.
    e.qpos[0], e.qvel[0] = torch.tensor(sim.d.qpos).float(), 0
    for x in (env.action, env.last_action, env.phase, env.delay, env.extra_goal, env.extra_now):
        x[:] = 0
    env.target[:] = env.last_target[:] = env.default
    env.reported[:] = torch.round(env.default / env.count) * env.count
    env.age[:] = 0
    for t in range(12):
        env.extra_goal[:] = env.extra_now[:] = 0
        sim.tick(0.05, 0.2)
        env.step(torch.full((1, 6), 0.2))
        a = env.obs()[0].numpy()
        probe = copy.copy(sim)
        b = Rehearsal.observation(probe, 0.05, 0.2)
        tolerance = np.full(OBS_DIM, 0.02)
        tolerance[0:3], tolerance[9:15], tolerance[15:21] = 0.15, 0.006, 0.6
        assert (np.abs(a - b) < tolerance).all(), (t, a - b)


def test_policy_file_round_trip(tmp_path, cfg):
    rng = np.random.default_rng(0)
    layers = [(rng.normal(size=(8, OBS_DIM)), rng.normal(size=8)), (rng.normal(size=(6, 8)), rng.normal(size=6))]
    p = zero_policy(cfg)
    p = Policy(layers, p.mean, p.std, p.action_scale, p.default_pose, p.gait_hz)
    x = rng.normal(size=OBS_DIM)
    p.save(tmp_path / "p.bin", x)
    assert np.allclose(Policy.load(tmp_path / "p.bin")(x), p(x))
    raw = bytearray((tmp_path / "p.bin").read_bytes())
    raw[100] ^= 1
    (tmp_path / "p.bin").write_bytes(raw)
    with pytest.raises(ValueError):
        Policy.load(tmp_path / "p.bin")


def test_graphics_engine_matches_processor_engine(cfg):
    """Runs the NVIDIA code path on the processor, so it checks the physics but not a real card."""
    pytest.importorskip("mujoco_warp")
    models = pm.random_models(cfg, 4, np.random.default_rng(0))
    a, b = engines.CpuEngine(models), engines.WarpEngine(models, "cpu")
    start = torch.tensor(models[0].qpos0).float()
    start[2] -= 0.0005  # soles clearly touching. At exactly zero, rounding decides whether they do
    a.qpos[:], b.qpos[:] = start, start
    ctrl = torch.zeros(4, 5, 9)
    ctrl[:, :, :6] = torch.tensor([0.1, 0.1, -0.1, 0.1, -0.1, 0.0])
    for _ in range(5):
        a.step(ctrl), b.step(ctrl)
    assert torch.allclose(a.qpos, b.qpos, atol=3e-3)
    assert torch.allclose(a.sensors[:, 3:5].bool().float(), b.sensors[:, 3:5].bool().float())
    # The four penguins must differ, or the randomization was lost on the way.
    assert (b.qpos[0] - b.qpos[1]).abs().max() > 1e-4


def test_task_runs_and_restarts(cfg):
    env = PenguinEnv(cfg, engines.CpuEngine(pm.random_models(cfg, 16, np.random.default_rng(0))))
    fell = 0
    for _ in range(150):
        reward, done, info = env.step(torch.randn(16, 6))
        assert torch.isfinite(env.obs()).all() and torch.isfinite(env.critic_obs()).all() and torch.isfinite(reward).all()
        fell += int(info["fell"].sum())
    assert fell > 0


def test_clearance_rules():
    """The worked examples in docs/policy-interface.md, then random targets with the speed limit."""
    before = torch.tensor([[5., 0, -3, 5, 0, -3], [-10, 0, 0, 10, 0, 0], [0, 25, 20, 0, -30, -10]])
    after = torch.tensor([[5., 0, -3, 5, 0, -3], [-0.5, 0, 0, 0.5, 0, 0], [0, 25, 5, 0, -30, 0]])
    assert torch.allclose(torch.rad2deg(keep_clear(torch.deg2rad(before))), after, atol=1e-3)
    limits = torch.deg2rad(torch.tensor([20., 30, 30, 20, 30, 30]))
    target = torch.zeros(5000, 6)
    for _ in range(30):
        want = keep_clear((torch.rand(5000, 6) * 2 - 1) * limits)
        target = target + (want - target).clamp(-0.2, 0.2)
        assert (target.abs() <= limits + 1e-5).all()
        assert (target[:, 3] - target[:, 0] <= torch.deg2rad(torch.tensor(1.0)) + 1e-5).all()
        for a, b in ((1, 2), (4, 5)):
            assert ((target[:, a] + target[:, b]).abs() <= limits[1] + 1e-5).all()


def test_saved_walk_still_works(cfg):
    """The policy in the repository walks forward for 5 seconds with the current settings."""
    path = config.ROOT / "policies" / "walk-v3.bin"
    sim = Rehearsal(cfg, Policy.load(path), seed=1)
    for _ in range(250):
        assert sim.tick(0.08, 0), "fell over"
    assert sim.d.qpos[0] > 0.2


def test_noise_can_always_shrink_again():
    """A joint at the noise limit must keep its learning signal, or it stays random for good."""
    from penguin_rl.ppo import Actor
    actor = Actor([8], 0.6)
    with torch.no_grad():
        actor.log_std.fill_(1.0)
    actor.limit_noise()
    assert torch.allclose(actor.noise(), torch.full((6,), actor.noise_limits[1]))
    actor.noise().sum().backward()
    assert (actor.log_std.grad > 0).all()


def ellipsoid_stl(path, centre, radii, n=16):
    """A closed smooth shape, written the way the 3D design exports its parts."""
    import struct
    up, around = np.linspace(0, np.pi, n), np.linspace(0, 2 * np.pi, 2 * n + 1)
    point = lambda a, b: np.array(centre) + np.array(radii) * [np.sin(a) * np.cos(b), np.sin(a) * np.sin(b), np.cos(a)]
    faces = []
    for a0, a1 in zip(up, up[1:]):
        for b0, b1 in zip(around, around[1:]):
            for corners in ((a0, b0), (a1, b0), (a1, b1)), ((a0, b0), (a1, b1), (a0, b1)):
                tri = [point(*c) for c in corners]
                if np.linalg.norm(np.cross(tri[1] - tri[0], tri[2] - tri[0])) > 1e-12:
                    faces.append(tri)
    with open(path, "wb") as f:
        f.write(bytes(80) + struct.pack("<I", len(faces)))
        for tri in faces:
            f.write(struct.pack("<12fH", 0, 0, 0, *np.concatenate(tri), 0))


@pytest.fixture
def design(tmp_path, cfg):
    """A made-up export with the same weights, joints and soles as the simple penguin."""
    import json
    import mujoco
    m = pm.build_model(cfg)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    hip = d.body("torso").xpos.copy()
    pieces = []
    for i in range(1, m.nbody):
        name = m.body(i).name
        turn = d.ximat[i].reshape(3, 3)
        full = turn @ np.diag(m.body_inertia[i]) @ turn.T
        centre = d.xipos[i] - hip
        b = cfg["body"]
        sole = name.endswith("foot")
        middle = centre if not sole else d.geom(f"{name[:-5]}_sole").xpos - hip
        ellipsoid_stl(tmp_path / f"{name}.stl", middle, [b["foot_length"] / 2, b["foot_width"] / 2, 0.010] if sole else [0.01] * 3)
        p = dict(name=name, mass=float(m.body_mass[i]), centre=centre.tolist(), meshes=[f"{name}.stl"],
                 inertia=[full[0, 0], full[1, 1], full[2, 2], full[0, 1], full[0, 2], full[1, 2]])
        if name != "torso":
            j = m.body_jntadr[i]
            p.update(parent=m.body(m.body_parentid[i]).name, joint=dict(
                name=m.joint(j).name, position=(d.xanchor[j] - hip).tolist(), axis=d.xaxis[j].tolist(), range=m.jnt_range[j].tolist()))
        pieces.append(p)
    path = tmp_path / "body.json"
    path.write_text(json.dumps({"pieces": pieces}))
    new = copy.deepcopy(cfg)
    new["body"]["file"] = str(path)
    return new


def test_exported_design_gives_the_same_penguin(cfg, design):
    a, b = pm.build_model(cfg), pm.build_model(design)
    names = lambda m: [m.joint(i).name for i in range(m.njnt)]
    assert names(a) == names(b)
    assert np.allclose(a.body_mass, b.body_mass, rtol=1e-6)
    assert np.allclose(a.jnt_range, b.jnt_range, atol=1e-6)
    assert np.allclose(a.dof_M0, b.dof_M0, rtol=1e-3)
    assert abs(pm.hip_height(cfg) - pm.hip_height(design)) < 1e-3
    design["body"]["full_contact"] = True
    assert (pm.build_model(design).geom_contype > 0).sum() == a.nbody  # the floor and every part


def test_saved_walk_works_on_the_exported_design(design):
    sim = Rehearsal(design, Policy.load(config.ROOT / "policies/walk-v3.bin"), noise=False)
    for _ in range(300):
        assert sim.tick(0.08, 0)
    assert sim.d.qpos[0] > 0.2


def test_sole_is_smooth_and_matches_the_design():
    cfg = config.load("hd1910")
    m = pm.build_model(cfg)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    for side in ("left", "right"):
        sole = m.geom(f"{side}_sole")
        assert sole.type[0] == mujoco.mjtGeom.mjGEOM_ELLIPSOID
        a, b, c = sole.size
        # The design's curve: height = x^2 / 258 + y^2 / 88, in millimetres.
        assert a * a / c == pytest.approx(0.129, rel=0.03) and b * b / c == pytest.approx(0.044, rel=0.03)
        assert abs(d.geom(f"{side}_sole").xpos[2] - c) < 2e-4
