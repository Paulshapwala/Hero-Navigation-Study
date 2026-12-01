# Facing-wall fit: whole-sensor approximation, N=256

Run date: 1 December 2026. Step 1 of the revised behavioural sensor model. This bench uses exact analytic intersections, not Genesis.

## Model

One optical-midpoint origin and the URDF sensor's outward +X direction represent the complete sensor. Separate emitter/receiver positions, inward optical tilts, E/D multiplication, surface-incidence multiplier and scene/reference correction are absent from this revised model. Those earlier experiments remain archived separately.

The cone half-angle is 16 sqrt(log2(20)) = 33.2627959 degrees. The 256 fixed golden-angle directions are approximately uniform in solid angle. Effective angular weights follow 2^(-(alpha/16deg)^2) and are normalized once across all rays. These chosen whole-sensor cone/weight parameters are provisional; the manufacturer's emitter half-angle alone does not establish complete sensor coverage.

Output is S = sum_j w_j h(t_j), where t_j is ray path distance and h is the fitted piecewise-linear table. A miss or path beyond the maximum gives zero. Missing rays never cause renormalization. Below-minimum hits raise an explicit unsupported/too-close error; no signal is invented. The supported path interval remains approximately 0.159-15.523 mm.

For a facing wall at axial distance d, t_j=d/u_xj. This defines a linear matrix mapping the table coefficients to predicted wall responses. Fit a nonnegative 81-knot table using least squares with penalties for departure from the original curve and departure in curvature. Six digitized samples are held out to select the penalty from six candidates. The final table is then refitted using all 31 samples. Held-out data belong to the same digitized curve, so this is numerical model selection, not independent physical validation.

## Results and limits

The plot and report show the full error, including the upper-range tail. The new single-origin baseline is already much closer to the reference than the earlier separated-emitter/receiver experiment; the dotted before-fit line is this new baseline, not that earlier experiment.

Over approximately 1-12 mm the fitted curve follows the reference closely. The hard maximum path length still produces losses near the upper boundary. At the maximum axial wall distance every sampled off-axis ray is outside range, so the predicted output is zero although the reference remains approximately 0.194. No finite fitted table can repair a measurement row with zero accepted rays. The mild upturn of the fitted table near that boundary is a fitting artifact and must not be interpreted as measured sensor physics. Do not silently widen range or discard misses to hide it.

Checks passed: unit rays, normalized fixed weights, direct-vs-matrix signal agreement, zero output for an empty scene, reduced output for missing target coverage, explicit handling of unsupported near distances and nonnegative kernel. Tilted-wall testing has not yet been performed; arbitrary material response remains unvalidated.

## Artifacts

- comparison.png/svg: predicted whole-sensor output, residual and fitted table.
- per-ray-response.csv: candidate fitted numerical kernel h; not a measured individual-ray property.
- rays.csv: ray directions and normalized angular weights.
- wall-sweep.csv and sample-fit.csv: numerical comparisons.
- report.json: settings, fitting selection, errors and functional checks.

Reproduce from project root:

```bash
python "sensor model/fit_whole_sensor_response.py" --data "sensor model/data/tcrt5000-distance-response.csv" --output-dir results/sensor-model/whole-sensor-fit-256
```

Next: decide whether the documented tail error is acceptable or revise the range convention explicitly, then run the tilt sweep. Neither a reference-normalization ratio nor extra E/D factors should be added to this model during that test.
