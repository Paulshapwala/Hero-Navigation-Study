# HeRo Navigation Study

Use the shared Genesis testbed to evaluate navigation algorithms and reproduce published models.

[Experiment 1 · How far does HeRo need to see?](experiments/experiment_01/README.md) explores how sensor range affects a single robot’s ability to find, enter, circle and leave a room in Arena 7. The study is at the design stage.

## Start here

From the project root with the existing environment, run

```bash
source .venv/bin/activate
python testbed/load-robots.py
```

Choose an arena from 0 to 7 and a group of 1 to 8 robots. Press Enter twice for Arena 3 with two stationary robots. For a quick placement check, use `python testbed/load-robots.py --arena 6 --robots 4 --check`.

| Task | Location |
| --- | --- |
| Load robots and reuse the physics, wheel controls or sensors | [testbed](testbed/) |
| Select a layout or rebuild the textures | [arenas](arenas/README.md) |
| Reproduce a paper or test a learned policy | [experiments](experiments/README.md) |
| Check motion, stationary IR or driving with IR | [drive](benchmarks/drive/README.md), [infrared](benchmarks/infrared/), [drive with IR](benchmarks/drive_ir/README.md) |
| Inspect the robot or check Genesis installation | [tools](tools/) |
| Find the URDF, meshes or sensor calibration | [hero-model](hero-model/README.md), [sensor model](sensor%20model/README.md) |

Generated runs stay under `results/`, which Git ignores. Existing measurements and reports retain their original paths. The local DDR references are also excluded. See [third-party provenance](THIRD_PARTY.md).

See [sensor options](testbed/sensors/README.md) to switch between the original optical model, a 20 cm HeRo approximation and an ideal adjustable range.

## What works today

The [combined driving and sensing demo](benchmarks/drive_ir/README.md) shows HeRo approaching a wall while eight simulated infrared sensors read the surrounding geometry. The robot follows a fixed velocity command. It does not yet steer or stop in response to sensor readings.

| Component | Progress |
| --- | --- |
| Robot model | The provisional URDF loads in Genesis on CPU with all eight sensor frames. |
| Infrared sensing | The legacy model uses 256 rays per sensor to estimate a relative signal. All 32 integration checks passed against analytical predictions. These checks assess the simulation model, not physical sensor accuracy. |
| Differential drive | Straight, turning and curved motion tests record actual and ideal trajectories. Motor, friction and caster settings remain provisional. |

## Original research roadmap · Obstacle density

**How does obstacle density affect a mobile robot’s ability to reach a goal?**

The original single-robot study will vary obstacle density while keeping the same Bug2-style navigation controller across trials.

1. **Close the control loop.** Use sensor readings to update wheel commands and test how the robot responds to obstacles.
2. **Implement navigation.** Add boundary following and goal seeking for a Bug2-style controller, then verify collision detection and scoring.
3. **Run the study.** Compare navigation performance across environments with different obstacle densities. No scored trials have been run yet.

My longer-term goal is to use the multi-robot testbed to study collective behaviours such as flocking and compare simulations with experiments on five physical HeRo robots.

## Setup

Run from this project folder. The driving and combined integration tests use Python 3.12 and Genesis World 1.5.0.

```bash
uv venv --python 3.12 --prompt hero-nav .venv
source .venv/bin/activate
echo "$VIRTUAL_ENV"
uv pip install torch --index-url https://download.pytorch.org/whl/cpu
uv pip install genesis-world
```

These installation commands are a development setup, not a version-locked reproduction of the tested environment. Record and lock dependency versions before scored runs.

## Installation and geometry checks

With the environment activated:

```bash
# Optional Genesis example with the bundled Franka arm
python tools/hello_genesis.py
python tools/load_hero.py --headless --steps 5
python tools/load_hero.py
```

The HeRo loader uses a fixed base and zero gravity for geometry inspection. Orange arrows indicate sensor directions; they are not distance measurements. Close the viewer to finish.

## Initial IR sensor baseline

With hero-nav activated, run:

```bash
python benchmarks/infrared/hero_ir_genesis.py
python benchmarks/infrared/hero_ir_genesis.py --wall-tilt-deg 60
python benchmarks/infrared/hero_ir_genesis.py --headless --steps 5
python benchmarks/infrared/hero_ir_genesis.py --headless --validate --report results/sensor-model/genesis-ir-v1/validation.json
```

This separate bench keeps the robot fixed and shows a wall near P6. It reads all eight 256-ray sensors; the displayed sparse arrows are actual optical query directions. The original tools/load_hero.py remains the geometry-only viewer. The frozen model is in `sensor model/data/initial-ir-v1/`. Validation reports are generated locally under `results/sensor-model/`.

## Small-box sensor test

```bash
python benchmarks/infrared/hero_ir_box_test.py
python benchmarks/infrared/hero_ir_box_test.py --viewer
```

Runs approach, P6/P7 coverage and two-box occlusion sweeps. The viewer option shows the sweeps and holds the final scene. Results are in results/sensor-model/genesis-box-v1/.

## Differential-drive test

```bash
python benchmarks/drive/hero_drive_genesis.py --v 0.02 --w 0 --duration 5
python benchmarks/drive/hero_drive_genesis.py --v 0 --w 0.5 --duration 5
python benchmarks/drive/hero_drive_genesis.py --v 0.02 --w 0.5 --duration 5
```

`v` is forward speed in m/s and `w` is yaw rate in rad/s. Add `--headless`
for a run without a viewer. Actual and ideal trajectories are saved under
`results/ddr/`. See [the driving test guide](benchmarks/drive/README.md) for
settings and limitations. This motion test does not activate the IR model.

## Combined driving and IR simulation

```bash
python benchmarks/drive_ir/hero_drive_ir_genesis.py
python benchmarks/drive_ir/hero_drive_ir_genesis.py --show-rays
python benchmarks/drive_ir/hero_drive_ir_genesis.py --headless --plot
```

A free robot drives toward a physical wall while all eight 256-ray IR sensors
read live geometry. The default command is 5 cm/s for 5 seconds. Commands
are constant; sensing does not yet control motion. See the
[combined simulation guide](benchmarks/drive_ir/README.md) for timing, logs and limitations.
Generated integration checks remain local under `results/drive-ir/`.

## Sensor response model

Functions, sampled data and plots are grouped in [sensor model](sensor%20model/README.md). The frozen baseline is in `sensor model/data/initial-ir-v1/`; its configuration and calibration report record assumptions and limits. Detailed project notes remain local under `docs/`.

```bash
python "sensor model/tcrt5000_response.py" 8.26 --angle-deg 60
python "sensor model/plot_tcrt5000_response.py"
```
