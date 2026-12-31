# The body file

The simulated penguin can be built from the 3D design itself, so its shapes, weights and joints match the parts you print. Set `file` under `[body]` in [penguin.toml](../penguin.toml) to the exported file, with its path from this folder. Left empty, the simulation uses simple shapes and the numbers in `[body]`.

Units are metres, kilograms and radians. Everything is in one frame: x forward, y to the penguin's left, z up, every joint at zero, and the origin midway between the two hip roll axes.

```json
{"pieces": [
  {"name": "torso", "mass": 0.2, "centre": [0, 0, 0.025], "inertia": [1e-4, 1e-4, 1e-4, 0, 0, 0], "meshes": ["torso.stl"]},
  {"name": "left_hip", "parent": "torso", "mass": 0.02, "centre": [0, 0.022, 0], "inertia": [1e-6, 1e-6, 1e-6, 0, 0, 0],
   "joint": {"name": "left_hip_roll", "position": [0, 0.022, 0], "axis": [1, 0, 0], "range": [-0.349, 0.349]},
   "meshes": ["left_hip.stl"]}
]}
```

- **Pieces:** `torso`, `head`, `left_flipper`, `right_flipper`, and for each side `_hip`, `_shank` and `_foot`. **Joints:** `head_yaw`, `left_flipper`, `right_flipper`, and for each side `_hip_roll`, `_hip_pitch` and `_ankle`.
- **Signs:** positive hip roll moves the foot to the left, positive hip pitch moves it back, and positive ankle points the toes down.
- **`mass`, `centre`, `inertia`:** of the whole piece, with its servos, battery and wires. Inertia is xx, yy, zz, xy, xz, yz about the piece's own centre of mass.
- **`meshes`:** STL files next to the body file. Contact uses the smallest shape without dents around each one, so split a dented part into several. The first mesh of a foot must be its sole, and must keep the sole's curve. We only draw that mesh: the part that touches the floor is a smooth egg shape fitted to its lowest 4 mm. Flat facets made the penguin steadier than a round sole really is, and made its turning depend on the MuJoCo version.

Normally only the soles touch the floor, which is fast. Set `full_contact = true` for falling, lying down and getting up.

The joint limits the policy uses are under `[joints]` in penguin.toml. Keep them within the ranges in the body file.
