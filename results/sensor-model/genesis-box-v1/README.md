# Small-box tests of initial IR baseline

Run date: 1 December 2026. Frozen model hero-ir-v1-cosine-20261201 in Genesis 1.4.5. Robot fixed-base with zero gravity; two fixed boxes are repositioned through controlled cases. Live collision geometry is queried by the existing CPU optical backend. No navigation or physical validation is claimed.

## Geometry and sweeps

Both boxes are 4 x 4 x 20 mm, centred at optical height. The approach sweep changes the P6-origin-to-front-face gap from 0.05 to 25 mm. At 0.05 mm the signal is explicitly unsupported; beyond maximum ray range the signal is zero. The box is finite, so its signal can be lower than a wall at the same front-face distance.

The sector sweep moves the target around the robot axle from 0 to 45 degrees at a 44 mm centre radius, orienting its front face toward the axle. It probes coverage between P6 and P7. Both sensors return zero at sampled bearings 11.5-32.5 degrees; no simultaneous detections occurred in the sampled sector. This gap is specific to this small target, radius, assumed cone and range. It is not a general physical HeRo coverage measurement or an angle-only field-of-view result.

The occlusion sweep places the rear target front face 12 mm before P6, and moves a second reflecting box sideways with its front face 5 mm before P6. A foreground hit replaces the farther contribution along that ray. When aligned, no rays hit the rear target; the total equals foreground-only response (about 0.722316). Rear-only response is about 0.146092. Total signal need not decrease under occlusion because the blocker itself reflects and is closer.

## Verification

Recorded all eight sensors at 172 positions (1376 sensor readings). Each signal and status was compared with an independent oriented-box slab-intersection calculation using the same frozen response model; the maximum signal difference was about 1.58e-6. Empty-scene, unsupported-close, beyond-range and foreground-only equivalence checks passed. The reference intersection calculation omits the floor because every floor hit is beyond the sensor range in this setup. Own-robot optical exclusion remains the established baseline policy; physical collision shapes remain enabled. Teleport sweeps are sensor tests, not collision-safe robot motions.

Artifacts: comparison.png/svg; readings.csv with all sensors, contribution counts and separate target/blocker signals; report.json with checks and geometry.

## Run

From the project root with hero-nav active:

```bash
python hero_ir_box_test.py
python hero_ir_box_test.py --viewer
```

Default runs the automated sweeps and saves results. --viewer shows the sweeps and then holds a final box 8.26 mm before P6 with sparse debug rays. Close the viewer or press Ctrl+C to finish. The debug rays depict the final static scene, not a continuously refreshed display.
