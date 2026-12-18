# Choosing a sensor model

Use the same arguments with the arena loader or with a paper's evaluation module.

```bash
python testbed/load-robots.py --arena 7 --robots 1 --sensor hero
python -m experiments.template.evaluate --arena 7 --robots 1 --sensor ideal --range-mm 250
python testbed/load-robots.py --arena 7 --robots 1 --sensor legacy
python benchmarks/infrared/test_planar.py
```

In Python, use `build_arena(7, 1, sensor="ideal", range_mm=250)`. Read `world.banks[0].read()` for a dictionary keyed by the original eight sensor labels. Keep the sensor name and range with each experiment. The caller controls sampling time.

| Model | Observation |
| --- | --- |
| legacy (default) | Existing 256-ray optical response per channel. Preserves the original status, relative signal and diagnostics. No inferred distance. |
| hero | One ray per channel with a 200 mm cutoff. For a hit at d metres, distance_m = max(d, 0.01) and relative_signal = (0.01 / distance_m)². |
| ideal | Exact ray distance up to L (default 200 mm). Relative signal = 1 − d/L. Set L with --range-mm. |

For both planar models a miss gives status no_detection, distance_m None and relative_signal zero. At the exact ideal cutoff a hit has status signal and score zero, so check status. Distances start at the optical face. The planar models use the eight existing mount poses projected onto the floor, wall rectangles and circular robot shells. They ignore reflections, floor tilt, protrusions, noise and beam width. To add a model, create its own response module and register the function in `RESPONSES` in `__init__.py`.

## From rays to readings

1. [sensor_bank.py](sensor_bank.py) rotates and translates the sensor mounts into arena coordinates using the robot pose.
2. [planar.py](planar.py) takes XY ray origins and unit directions and returns the nearest distance per ray in metres, or infinity on a miss. A hit point can be reconstructed as `origin + distance * direction`.
3. [hero.py](hero.py) or [ideal.py](ideal.py) converts each distance into a status, measured range and relative signal. The policy receives these readings without world coordinates.

The separate [legacy optics](../../sensor%20model/genesis_ir.py) use 3D collision geometry and the [frozen calibration data](../../sensor%20model/data/initial-ir-v1/).

The [HeRo documentation](https://verlab.github.io/hero_common/materials/) gives up to 20 cm. The [firmware](https://github.com/verlab/hero_common/blob/6b4363a24eb426f4fce7b22f532ab44783ab3964/hero_firmware/firmware/RangeSensor.ino#L122-L126) estimates distance from intensity with a per-channel factor. Its conversion clamps to 1–22 cm and adds the radius for published scan ranges. Our 20 cm detection threshold and unit normalization are simulation choices. This does not predict raw ADC readings. The [Gazebo model](https://github.com/verlab/hero_common/blob/6b4363a24eb426f4fce7b22f532ab44783ab3964/hero_description/urdf/laser.gazebo.xacro) uses 16 rays. Our eight outputs correspond to the physical channels.
