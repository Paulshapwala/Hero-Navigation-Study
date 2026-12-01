# Whole-sensor response refit with cosine incidence

Run date: 1 December 2026. This is the revised candidate requested after the no-incidence tilt sweep. Earlier results are retained separately.

## Signal model

S = sum_j w_j h(t_j) max(0,cos(theta_j)), with fixed normalized angular weights and a single sensor-midpoint origin. For a unit outgoing ray u and an obstacle's outward unit normal n, cos(theta)=dot(n,-u). Each ray uses its own hit normal; a global wall angle is not substituted for all rays. The cosine is a provisional diffuse-surface approximation, not measured TCRT5000 angular behaviour.

The 256-ray pattern, approximately 33.263-degree effective cone, effective angular weighting, supported path interval and missed-ray rules are unchanged. Missing and beyond-range rays contribute zero without renormalization; below-minimum hits remain unsupported. No separate emitter/receiver factors or scene/reference division are used.

The facing-wall fit now includes per-ray cos(theta)=u_x in its forward matrix. An 81-knot nonnegative lookup table is refitted; the same held-out sample selection procedure chooses regularization (0.01 in this run), followed by a fit to all 31 digitized samples. Do not multiply the old no-incidence fitted kernel by cosine and call it the refitted model.

## Results and limits

At 8.26 mm, facing-wall response is 0.460135 versus reference 0.462302. Dense-grid RMSE over 1-12 mm is approximately 0.001975 relative signal units. These errors concern the digitized reference, not independent physical measurements. The hard-range endpoint discrepancy persists: at 15.523 mm axial wall distance no sampled oblique path remains in range. The fitted table's high-distance upturn is a compensation artifact, not physical evidence. A per-ray kernel can exceed a relative value of one because it is a fitted component of a weighted sensor response, not a physical per-ray measurement.

Functional checks include fixed weights, empty-scene zero, missing-coverage signal reduction, unsupported close hits, matrix/API agreement and incidence factors 1 at normal, 0.5 at 60 degrees, zero at grazing and back-facing orientation.

Reproduce from project root:

```bash
python "sensor model/fit_whole_sensor_response.py" --data "sensor model/data/tcrt5000-distance-response.csv" --output-dir results/sensor-model/whole-sensor-fit-incidence-256 --incidence
```

The companion tilted-wall test uses this frozen refitted table; see ../whole-sensor-tilt-incidence-256/.
