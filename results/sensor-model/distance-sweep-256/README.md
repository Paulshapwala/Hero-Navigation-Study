# 256-ray flat-wall distance sweep

Run date: 1 December 2026. This is an analytic geometry benchmark of the proposed equations, not a Genesis raycaster integration or physical validation.

## Configuration

- 256 fixed deterministic golden-angle directions, approximately uniform in solid angle over the transmitter cap; equal sampling weights 1/256.
- Proposed optical origins (0,-1.35,0) mm and (0,+1.35,0) mm relative to the sensor midpoint, with inward yaw tilts of +13.5 and -13.5 degrees.
- Assumed rotationally symmetric Gaussian emission and receiver response, half-response angles 16 and 30 degrees, both truncated at relative factor 0.05.
- Infinite opaque wall x=d facing the sensor, normal (-1,0,0). Both optical origins remain on the same side; all first-hit and return paths are clear by construction. There are no other scene objects.
- Wall distance d is axial separation from the sensor midpoint. The per-ray lookup uses transmitter-to-hit Euclidean distance. This is an explicit provisional convention, not a claim that it matches the manufacturer's reference-distance definition.
- Per-ray distance cutoff uses the inclusive sampled interval. Above it contributes zero; below it is unsupported. This sweep produces no below-minimum ray distances.
- Raw contributions: (1/256) E(alpha) D(beta) f(transmitter_distance) cos(incidence), accepted only inside receiver coverage and distance limits. No reference normalization or fitted gain is applied (C=1).

## Findings

The raw response does not reproduce the datasheet curve: its peak moves from the reference peak near 2.384 mm to about 3.693 mm and its amplitude decreases. The ratio to the reference varies with distance, so a single constant gain cannot reproduce the full curve. This is a model discrepancy, not evidence that the physical sensor has this response.

The receiver-cone cutoff produces an artificial near-distance rejection. At the far end, oblique rays exceed the per-ray distance limit before the wall's axial separation reaches that limit, leading to progressive signal loss and a zero raw output at the maximum axial wall separation. These effects demonstrate sensitivity to the chosen angular truncation, point geometry and distance convention.

Next resolve reference-distance meaning and how a whole-sensor distance curve is incorporated into a multi-ray model. Do not conceal the discrepancy by renormalizing only detected rays or fitting a single arbitrary gain. A reference-response calibration or revised per-ray response kernel needs its own explicit design and validation.

## Outputs

- comparison.png and comparison.svg: reference signal, raw sum, ratio, and contributing-ray counts.
- sweep.csv: one row per wall position.
- per-ray.csv: geometry, angular factors, accept/reject flags and contribution for every ray at every position.
- report.json: configuration, numerical checks, peak values and limitations.

Reproduce from the project root:

```bash
python "sensor model/distance_sweep_256.py" --output-dir results/sensor-model/distance-sweep-256
```
