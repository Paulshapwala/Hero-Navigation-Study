# N=256 reference-ratio test

Run date: 1 December 2026. Analytic wall geometry, not a Genesis integration or physical validation.

Uses the same 256 rays and adopted provisional geometry saved by distance_sweep_256.py. The original per-ray distance acceptance and receiver angular acceptance are retained in both reference and scene geometric sums. Unlike the earlier model, the distance curve f is evaluated once at the wall's axial distance, not once per ray at its slant distance.

For the complete wall, calculate G_reference = sum(q E D v cos(theta)) over accepted rays. For a scene consisting of only the upper half of the same plane (z>=0), omit the missing lower-half surface contributions to form G_scene. This is a target coverage test, not a reflecting blocker or a complete multi-object occlusion simulation.

Output is S = f(d) G_scene/G_reference. Reference geometry is fixed at each distance; no renormalization of the surviving scene rays occurs. Full wall and empty scene are control cases.

Of 335 sampled distances, 323 have a positive reference sum and 12 have zero reference sum. Full-wall response matches f exactly where defined, as guaranteed algebraically. At 8.26 mm, reference response and corrected full-wall response are 0.462301669; upper half-wall ratio is 0.509266773 and corrected response is 0.235434879. The half-wall ratio is near, rather than exactly, one half because finite sampling is not perfectly symmetric.

Zero-reference cases are kept undefined, not assigned a signal. The 323 defined sampled positions span approximately 0.569-15.472 mm; these are sample results, not newly selected detection limits. No zero-support geometry or cutoff issue has been fixed by this calibration. Dividing by very small reference sums can amplify numerical or model errors. A more demanding validation must use independent reference information and scenes that are not guaranteed by the calibration construction.

This formulation is currently restricted to planar targets sharing an axial distance. It does not define how to combine surfaces at different distances. It is a proposed empirical correction, not a new physical law.

Outputs: comparison.png/svg, sweep.csv and report.json. Reproduce from project root:

```bash
python "sensor model/test_reference_ratio_256.py" --input-dir results/sensor-model/distance-sweep-256 --output-dir results/sensor-model/reference-ratio-256
```
