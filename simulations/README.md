# Differential-drive test

From the project root, with `hero-nav` activated:

```bash
# Straight: 2 cm/s for 5 seconds
python simulations/hero_drive_genesis.py --v 0.02 --w 0 --duration 5

# Turn in place: positive w turns left
python simulations/hero_drive_genesis.py --v 0 --w 0.5 --duration 5

# Follow a curve
python simulations/hero_drive_genesis.py --v 0.02 --w 0.5 --duration 5

# Run without a viewer
python simulations/hero_drive_genesis.py --headless --v 0.02 --w 0 --duration 2
```

`v` is forward speed in m/s and `w` is yaw rate in rad/s, not a heading.
The script imports `controllers/ddr_controller.py`, converts these inputs
to wheel angular speeds and commands Genesis's wheel velocity controllers.
Gravity, motor forces and floor contact produce the actual motion.
The command runs for the specified simulation time, then commands zero wheel
speed and advances another 0.5 seconds for braking before exiting.
Close the viewer or press Ctrl+C to finish early.

The script settles the robot for 0.5 seconds before recording its starting
pose. Results are saved under a new timestamped `results/ddr/` folder;
`--output-dir PATH` selects a destination instead. `trajectory.csv` records
actual pose and wheel rates alongside the ideal constant-command trajectory.
`report.json` includes settings, endpoint errors and a separate pose after
braking. Actual trajectory includes motor acceleration and possible slip;
the ideal prediction assumes instantaneous response and no slip.

Geometry comes from `hero-model/sensors.json`: nominal wheel radius 25 mm
and centre separation 64.6 mm. Commands exceeding the URDF's 20 rad/s
wheel-speed limit are rejected. Motor torque is capped at the provisional
URDF limit of 0.1 N m, with a provisional velocity gain of 0.01.
Wheel friction is 0.8; floor and base-link friction are 0.02. Genesis
uses the larger coefficient at a contact, preserving wheel traction while
allowing the supports to slide. Base-link friction is low because the
caster shapes are fixed parts of the body rather than independently rolling
balls. This is a provisional low-drag support approximation, not calibrated
caster dynamics. Default joint armature is set to zero so Genesis does not
add its generic 0.1 kg m² motor inertia to these small wheels; rotor inertia
is not calibrated. Self-collision is disabled because conservative chassis
collision geometry overlaps the wheel recesses.

This test exercises motion only. IR sensing, collision scoring, heading
feedback and Bug2 are not connected yet. These settings and the estimated
masses/inertias require validation before navigation experiments.

## Fixed-physics speed sweep

```bash
uv pip install matplotlib
python simulations/hero_drive_sweep.py
```

Runs 17 ten-second cases using the same scene builder and unchanged physics.
The completed 2 December sweep produced local results in
`results/ddr/speed-sweep-20261202/`. Generated results are excluded from Git.
HeRo's [published linear speed](https://verlab.github.io/hero_common/materials/)
is 0.25 m/s. Our configured wheel limit permits ideal straight motion at
0.50 m/s and in-place rotation at 15.48 rad/s; these are model limits, not
verified hardware capabilities. The sweep also tests the derived 7.74 rad/s
rotation rate from opposite wheel ground speeds of 0.25 m/s on our 64.6 mm track.
Rate errors are averages over each trial's final five seconds; one run per
command does not establish repeatability.
Plots can be regenerated without simulation using `--plot-only RESULT_FOLDER`.

## Combined driving and sensing

See [the combined simulation guide](README-drive-ir.md) for
`hero_drive_ir_genesis.py`, which attaches all eight frozen IR models to
the moving robot and adds a physical wall.
