# Initial HeRo IR model in Genesis

Baseline: `hero-ir-v1-cosine-20261201`, adopted 1 December 2026. This is a provisional behavioural model, not a validated reproduction of physical TCRT5000 output.

## Model

Each retained URDF sensor frame supplies the live optical-midpoint position and outward orientation. Each sensor casts the frozen 256-ray pattern across the approximately 33.263-degree effective cone. First-hit collision-surface intersections supply the path distance and outward triangle normal. Signal is the sum of fixed normalized angular weight times fitted per-ray response times max(0,cos(theta)).

The response table, ray pattern, calibration report and checksums are frozen in `sensor model/data/initial-ir-v1/`. Runtime verifies checksums before loading. The original digitized curve and previous candidate results remain unchanged. ADC conversion, ambient noise, material reflectivity variation and electronics are not simulated.

Misses and paths above approximately 15.523 mm contribute zero without reweighting remaining rays. A hit below approximately 0.159 mm makes the reading `too_close_unsupported` with `relative_signal=None`; it is never silently reported as clear space. The discontinuous far cutoff and fitted-kernel tail artifact remain documented limitations.

## Genesis integration

`sensor model/genesis_ir.py` provides `InitialIRModel` and `GenesisIRBank`. Create the bank after `scene.build()` and retain the eight sensor links when importing the URDF. `bank.read()` returns one relative signal and status per sensor. `bank.read(diagnostics=True)` also returns hit points, normals, ray directions, distances, owning collision-geometry IDs and contributions. Hidden geometry data are diagnostics, not navigation-controller inputs.

The optical query uses CPU trimesh raycasting over live Genesis rigid collision vertices and faces. It is not Genesis's native raycaster sensor: that interface does not expose hit normals. This initial implementation returns first-hit normals directly, follows changing geometry poses, and requires no Genesis modifications. It supports one unbatched rigid scene. A mesh snapshot is rebuilt per read, so this is a correctness-first baseline rather than a GPU-throughput implementation. Requires the project's NumPy, trimesh and rtree packages; fitting additionally uses SciPy and matplotlib.

The sensing robot's own collision geometry is excluded from its optical mesh, while other entities, including other robots, remain eligible. Physics collisions are retained. This explicit optical self-exclusion is needed because the current conservative body cylinder encloses the provisional sensor origins. It also means self-shadowing by the robot is not simulated. A physically accurate self-occlusion model requires refining the body collider and mounting geometry.

Readings are on demand after simulation steps. The demo uses dt=0.01 s; this does not claim the physical firmware's sampling rate. Choose and freeze controller/sensor scheduling before scored trials. The demo robot is fixed-base with zero gravity, and does not implement navigation or wheel control.

## Run

From the project root with hero-nav activated:

```bash
python hero_ir_genesis.py
python hero_ir_genesis.py --wall-distance-mm 8.26 --wall-tilt-deg 60
python hero_ir_genesis.py --headless --steps 5
python hero_ir_genesis.py --headless --validate --report results/sensor-model/genesis-ir-v1/validation.json
```

The viewer shows the fixed robot and a target at P6, with a sparse selection of debug rays from each sensor. Debug rays are drawn at the initial inspected pose. Close the viewer to finish. Console output contains all eight relative readings and statuses.

The validation suite checks all eight sensor frames against analytical wall predictions, multiple distances and wall tilts, missing target coverage, empty scene, beyond-range and unsupported close cases, a reflecting foreground blocker hiding part of a wall, and a translated/rotated robot pose. A reflecting blocker replaces hidden wall contributions with its own contributions; it is not expected to simply reduce the signal. The completed report is the authority for which checks passed.
