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

## Current status

Genesis runs on CPU. The provisional assembled URDF and all eight sensor frames load successfully. Initial sensor baseline hero-ir-v1-cosine-20261201 now produces eight relative signals from live Genesis collision geometry using CPU optical ray queries. All 32 analytic-agreement integration checks passed. A separate differential-drive test now commands the wheel joints of a free robot with gravity and floor contact. Its motor, friction and caster settings are provisional; collision scoring, boundary following and Bug2 remain unimplemented. No scored experiments have been run.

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
