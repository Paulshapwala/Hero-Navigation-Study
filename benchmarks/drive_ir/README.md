# Combined driving and IR simulation

From the project root with `hero-nav` activated:

```bash
# Moving robot, all eight sensors, and a physical wall
python benchmarks/drive_ir/hero_drive_ir_genesis.py

# Add a moving, sparse visualization of the sensor rays
python benchmarks/drive_ir/hero_drive_ir_genesis.py --show-rays

# Choose forward speed and yaw rate explicitly
python benchmarks/drive_ir/hero_drive_ir_genesis.py --v 0.10 --w 0 --duration 5

# Empty-space motion and sensing
python benchmarks/drive_ir/hero_drive_ir_genesis.py --empty --v 0.05 --w 0.5 --duration 3

# Save a plot without opening a viewer (requires matplotlib)
python benchmarks/drive_ir/hero_drive_ir_genesis.py --headless --plot
```

`v` is m/s and `w` is rad/s. The intended forward-speed range is 0.05–0.25
m/s; the script does not add a clamp to that range. It retains the configured
20 rad/s wheel-target guard used by the driving test.

The default command is v = 0.05 m/s, w = 0 for 5 seconds. A fixed wall has
its front face at world x = 0.20 m, spans y = -0.10 to +0.10 m and reaches
0.10 m above the floor. `--wall-x` changes the front-face coordinate.
The robot drives toward it, begins sensing at close range, and continues
commanding forward motion when the wall physically blocks it. This is a
constant-command integration bench; readings do not yet alter the command.
It is not an obstacle-avoidance or Bug2 controller.

The scene reuses `testbed.physics.build_scene`, with the existing gravity,
motor, friction and caster approximations. It keeps all eight fixed sensor
links so their world positions and directions follow the moving robot. The
frozen `hero-ir-v1-cosine-20261201` model and its calibration files are reused
unchanged: 256 rays per sensor, first opaque surface hit, incidence factor,
fixed normalized weights and no renormalization of misses. Own-robot geometry
is excluded from optical queries only; physical collisions remain active.

The supported ray-path range is approximately 0.159–15.523 mm, measured from
each sensor's optical midpoint. A distant wall initially gives no detection.
Signal intensity is not a direct distance estimate and is not globally
monotonic with distance. The model provides `signal`, `no_detection`, and
`too_close_unsupported` status; undefined too-close readings stay distinct
from zero. Pose and proximity data are separate signals.

This bench samples all eight sensors once per 0.01-second physics step
(100 Hz), after the robot moves. That is an explicit demo timing choice,
not the physical firmware's update rate. Sparse debug rays refresh at 10 Hz;
only 8 of each sensor's 256 rays are drawn. Ray length is capped at the model
range. The CPU ray queries may make wall-clock execution slower than simulated
time; simulation time is the timestamp used in the logs.

Runs settle for 0.5 seconds before commanding motion. At the end, zero wheel
speed is commanded and braking is simulated for another 0.5 seconds. Logging
continues through braking. Close the viewer or press Ctrl+C to finish early.
Automatic stopping here is the end-of-test command, not sensor feedback.

Results are saved under a new timestamped `results/drive-ir/` folder, or
`--output-dir PATH`:

- `motion.csv`: actual pose and measured wheel rates at every sample.
- `sensors.csv`: time, sensor ID, relative signal, status, ray counts, exact world optical-centre coordinates and distance to the wall front face (blank in empty scenes).
- `report.json`: commands, timing, sensor model ID, physics settings and run summary.
- `drive-and-sensors.png`: actual path and eight signal traces with `--plot`.

Initial checks and their outputs are in `results/drive-ir/initial-*`. Mass,
inertia, motor gains, friction and fixed low-friction caster proxies remain
provisional. No sensor-to-distance interpretation, heading feedback, collision
scoring or navigation algorithm is introduced by this integration.

## Plot against actual wall distance

```bash
python benchmarks/drive_ir/plot_ir_outputs.py RESULT_FOLDER --distance
```

This requires a run made with optical-centre logging enabled. Distance is
the shortest 3D distance from each sensor optical midpoint to the finite
front face of the wall, calculated from live sensor-link coordinates.
It is diagnostic ground truth, not an estimated distance from the IR signal
and not a navigation-controller input. Curves preserve chronological order
because distance and viewing angle can change independently.
