"""Builds the simulated penguin from the file the 3D design exports, so shapes and weights match the real parts.

The file lists every moving piece. All positions are in one frame, in metres: x forward, y left, z up, with
every joint at zero and the origin midway between the hip roll axes. See docs/body-file.md.
"""
import json
from pathlib import Path

import mujoco
import numpy as np

COLOURS = {"foot": "0.88 0.22 0.20 1", "shank": "0.88 0.22 0.20 1"}
TOUCH = ' contype="1" conaffinity="1" condim="4" solref=".008 1"'
EXTRA_PIECES = ["head", "left_flipper", "right_flipper"]


def load(path) -> dict:
    path = Path(path)
    data = json.loads(path.read_text(encoding="utf-8"))
    pieces = {p["name"]: p for p in data["pieces"]}
    for p in pieces.values():
        p["meshes"] = [path.parent / m for m in p.get("meshes", [])]
        inertia = np.array(p["inertia"], float)
        full = np.diag(inertia[:3])
        full[0, 1] = full[1, 0] = inertia[3]
        full[0, 2] = full[2, 0] = inertia[4]
        full[1, 2] = full[2, 1] = inertia[5]
        e = np.linalg.eigvalsh(full)
        if p["mass"] <= 0 or e[0] <= 0 or e[0] + e[1] < e[2] * 0.999:
            raise ValueError(f"{path.name}: the mass or inertia of {p['name']} is not possible for a solid object")
        if p["name"] != "torso" and p["parent"] not in pieces:
            raise ValueError(f"{path.name}: {p['name']} hangs from {p['parent']}, which is not in the file")
    return pieces


def lowest_point(piece) -> np.ndarray:
    """Where a foot touches the floor when the penguin stands straight."""
    points = np.concatenate([vertices(m) for m in piece["meshes"]])
    low = points[:, 2].min()
    return np.array([*points[points[:, 2] < low + 1e-4][:, :2].mean(0), low])


def smooth_sole(piece) -> tuple[np.ndarray, np.ndarray]:
    """Centre and radii of an egg shape with the same curve as the underside of the foot.

    The exported mesh is made of flat facets of several millimetres. The penguin would balance on those flats, and
    how well it turns would depend on how the simulator handles them. The printed sole is a smooth curve.
    """
    points = vertices(piece["meshes"][0])
    low = points[:, 2].min()
    near = points[points[:, 2] < low + 0.004]
    x, y, z = near.T
    grid = np.stack([x * x, y * y, x, y, np.ones(len(x))], 1)
    fit = np.linalg.lstsq(grid, z, rcond=None)[0]
    off = np.abs(grid @ fit - z).max()
    if fit[0] <= 0 or fit[1] <= 0 or off > 3e-4:
        raise ValueError(f"{piece['name']}: the sole is not a smooth rounded shape ({off * 1000:.1f} mm off)")
    half_width = np.ptp(points[:, 1]) / 2
    half_height = half_width**2 * 2 * fit[1]
    half_length = (half_height / (2 * fit[0])) ** 0.5
    cx, cy = -fit[2] / (2 * fit[0]), -fit[3] / (2 * fit[1])
    bottom = fit[4] - fit[0] * cx**2 - fit[1] * cy**2
    return np.array([cx, cy, bottom + half_height]), np.array([half_length, half_width, half_height])


def vertices(mesh) -> np.ndarray:
    spec = mujoco.MjSpec()
    spec.add_mesh(name="m", file=str(mesh), inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="m")
    m = spec.compile()
    # MuJoCo recentres and turns meshes, so put the points back where the file had them.
    turn = np.zeros(9)
    mujoco.mju_quat2Mat(turn, m.mesh_quat[0])
    return m.mesh_vert @ turn.reshape(3, 3).T + m.mesh_pos[0]


def hip_height(pieces) -> float:
    return -float(min(lowest_point(pieces[f"{s}_foot"])[2] for s in ("left", "right")))


def body_xml(pieces, full_contact: bool, flat_facets: bool = False) -> tuple[str, str]:
    """The mesh list and the tree of bodies. Only the soles touch things unless full_contact is on.

    flat_facets lets the exported mesh touch the floor instead of the smooth sole, only for comparing."""
    assets, order = [], {name: i for i, name in enumerate(EXTRA_PIECES)}

    def piece_xml(p, origin):
        name, joint = p["name"], p.get("joint")
        here = np.array(joint["position"], float) if joint else np.zeros(3)
        kind = name.split("_")[-1]
        numbers = lambda v: " ".join(f"{x:.9g}" for x in v)
        xml = f'<body name="{name}" pos="{numbers(here - origin)}">\n' if joint else ""
        if joint:
            xml += (f'<joint name="{joint["name"]}" class="servo" axis="{numbers(joint["axis"])}" '
                    f'range="{numbers(np.degrees(joint["range"]))}"/>\n')
        xml += f'<inertial mass="{p["mass"]}" pos="{numbers(np.array(p["centre"]) - here)}" fullinertia="{numbers(p["inertia"])}"/>\n'
        for i, mesh in enumerate(p["meshes"]):
            assets.append(f'<mesh name="{name}_{i}" file="{mesh.resolve()}" inertia="shell"/>')
            is_sole = kind == "foot" and i == 0
            touches = flat_facets if is_sole else full_contact
            geom_name = f"{name[:-5]}_sole" if is_sole and flat_facets else f"{name}_{i}"
            xml += (f'<geom name="{geom_name}" type="mesh" mesh="{name}_{i}" pos="{numbers(-here)}" rgba="{COLOURS.get(kind, "0.55 0.78 0.95 1")}"'
                    + (TOUCH if touches else "") + "/>\n")
        if kind == "foot" and not flat_facets:
            centre, radii = smooth_sole(p)
            xml += f'<geom name="{name[:-5]}_sole" type="ellipsoid" pos="{numbers(centre - here)}" size="{numbers(radii)}" rgba="0 0 0 0"{TOUCH}/>\n'
        if kind == "foot":
            xml += f'<site name="{name[:-5]}_sole" pos="{numbers(lowest_point(p) - here)}" size=".002"/>\n'
        # Head and flippers first, then the legs: the rest of the code relies on this order.
        children = [c for c in pieces.values() if c.get("parent") == name]
        for c in sorted(children, key=lambda c: (order.get(c["name"], 9), c["name"])):
            xml += piece_xml(c, here)
        return xml + ("</body>\n" if joint else "")

    tree = piece_xml(pieces["torso"], np.zeros(3))  # also fills in assets
    return "\n".join(assets), tree
