# HeRo Navigation Study

Investigate how obstacle density affects goal-directed navigation by a simulated HeRo robot using one fixed Bug2-style controller. Planned duration: 3–4 weeks, starting 3 November 2026.

## Current status

Genesis runs on CPU. The provisional assembled URDF and all eight sensor frames load successfully. Initial sensor baseline hero-ir-v1-cosine-20261201 now produces eight relative signals from live Genesis collision geometry using CPU optical ray queries. All 32 analytic-agreement integration checks passed. Mobile-robot motion, collision scoring, boundary following and Bug2 remain unimplemented in the study loader. No scored experiments have been run.

## Setup

Run from this project folder. The existing environment uses Python 3.12.16 and Genesis World 1.4.5.

```bash
uv venv --python 3.12 --prompt hero-nav .venv
source .venv/bin/activate
echo "$VIRTUAL_ENV"
uv pip install torch --index-url https://download.pytorch.org/whl/cpu
uv pip install genesis-world
```

These installation commands are a development setup, not a version-locked reproduction of the tested environment. Record and lock dependency versions before scored runs.

## Run

With the environment activated:

```bash
python hello_genesis.py
python load_hero.py --headless --steps 5
python load_hero.py
```

The HeRo loader uses a fixed base and zero gravity for geometry inspection. Orange arrows indicate sensor directions; they are not distance measurements. Close the viewer to finish.

## Initial IR sensor baseline

With hero-nav activated, run:

```bash
python hero_ir_genesis.py
python hero_ir_genesis.py --wall-tilt-deg 60
python hero_ir_genesis.py --headless --steps 5
python hero_ir_genesis.py --headless --validate --report results/sensor-model/genesis-ir-v1/validation.json
```

This separate bench keeps the robot fixed and shows a wall near P6. It reads all eight 256-ray sensors; the displayed sparse arrows are actual optical query directions. The original load_hero.py remains the geometry-only viewer. See the [integration results guide](results/sensor-model/genesis-ir-v1/README.md) for the frozen model, range policy, optical self-exclusion, CPU ray backend and limitations.

## Small-box sensor test

```bash
python hero_ir_box_test.py
python hero_ir_box_test.py --viewer
```

Runs approach, P6/P7 coverage and two-box occlusion sweeps. The viewer option shows the sweeps and holds the final scene. Results are in results/sensor-model/genesis-box-v1/.

## Project contents

- `hero-model/`: provisional URDF, meshes and sensor poses.
- `sensor model/`: response functions, frozen initial model, calibration data and checks.
- `hero_ir_genesis.py`: stationary eight-sensor Genesis demo and integration checks.
- `hero_ir_box_test.py`: approach, coverage and two-box occlusion tests.
- `results/sensor-model/`: selected calibration and validation evidence.
- `experiments/`: future navigation trial configurations.
- `docs/`: local project notes and work log, intentionally excluded from Git.

The upstream `hero_common/` checkout is also excluded. The demos use the included `hero-model/` package, so that checkout is not required to run them. See [third-party provenance](THIRD_PARTY.md) for source attribution.

## Next milestone

Integrate the frozen sensor baseline with mobile robot control, define controller/sensor update timing, and validate navigation behaviour before density trials.

## Sensor response model

Functions, sampled data and plots are grouped in [sensor model](sensor%20model/README.md). The frozen baseline is in `sensor model/data/initial-ir-v1/`; its configuration and calibration report record assumptions and limits. Detailed project notes remain local under `docs/`.

```bash
python "sensor model/tcrt5000_response.py" 8.26 --angle-deg 60
python "sensor model/plot_tcrt5000_response.py"
```
