# Tilt sweep with provisional cosine incidence

Run date: 1 December 2026. Analytic geometry, not Genesis or physical validation.

Uses the frozen cosine-aware lookup table from whole-sensor-fit-incidence-256. Sweep -75 to +75 degrees about Y and Z at five fixed central-axis wall distances, retaining all range and angular settings. Compare 256 and 2048 rays with the same kernel and no refit. The new model is S=sum(w h(t) max(0,cos(theta))), where theta is computed separately for each ray from the surface normal. No additional emitter/receiver sensitivities or reference ratios are used.

The facing plane's normal toward the wall is m; its obstacle outward normal is -m, so the positive incidence cosine equals dot(m,u). Reversing physical facing orientation is distinct from merely changing the sign convention of a two-sided geometric plane. The analytic test uses the facing surface. The normal-vector implementation clips grazing/back-facing contributions to zero.

At 8.26 mm centre distance:

| Tilt | Previous no-incidence output | Cosine-aware refit output |
|---|---:|---:|
| 0 degrees | 0.455741 | 0.460135 |
| 30 degrees | 0.454594 | 0.406582 |
| 60 degrees | 0.432500 | 0.262132 |
| 75 degrees | 0.436198 | 0.183555 |

The new angular dependence follows the deliberately introduced cosine assumption; it is not established by the facing-wall datasheet fit. Maximum absolute 256-vs-2048 difference across this tested sweep is approximately 0.00414 signal units. The hard path-range cutoff and its resulting small steps persist. At steep tilt the plane's nearest distance decreases even though its central intersection is fixed; output includes both that geometric effect and the cosine factor.

Checks passed: exact ray-plane intersections, unit normals, finite nonnegative outputs, no unsupported close hits in these configurations, direct interpolation/model API agreement. Empty/missed-ray and incidence-factor checks are also recorded in the fit report.

Artifacts: comparison.png/svg (five distances, direct before/after at 8.26 mm, ray-count sensitivity), tilt-sweep.csv and report.json.

Reproduce from project root:

```bash
python "sensor model/test_whole_sensor_tilts.py" --fit-dir results/sensor-model/whole-sensor-fit-incidence-256 --output-dir results/sensor-model/whole-sensor-tilt-incidence-256 --baseline-dir results/sensor-model/whole-sensor-tilt-256
```

The test reads incidence_enabled from the fit report to prevent an accidental mismatch between the fitted model and its tilt evaluation. Omitting --baseline-dir only omits the before/after comparison panel.
