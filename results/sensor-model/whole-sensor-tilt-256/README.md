# Tilt sweep of the fitted whole-sensor approximation

Run date: 1 December 2026. Analytic infinite-plane intersections, not Genesis or physical validation.

The fitted per-ray table and angular parameters from whole-sensor-fit-256 are frozen. No additional incidence cosine, emitter/receiver factors or reference-ratio correction are applied. Misses and paths above the adopted maximum contribute zero with unchanged angular weights.

Rotate the plane about (d,0,0) so its intersection with the sensor's central axis remains at d. Sweep -75 to +75 degrees in 0.5-degree steps about Z and Y, using right-hand rotation conventions. Positive Z tilt has plane normal (cos(gamma),sin(gamma),0); positive Y tilt has normal (cos(gamma),0,-sin(gamma)). The sign of the normal can be reversed without changing the plane intersection equation. Central distances are 1, 2.3841059603, 5, 8.26 and 12 mm. The perpendicular distance from the origin to the plane decreases to d*cos(gamma); holding the central intersection fixed does not hold nearest wall distance fixed.

Each ray intersection has path length t = d*cos(gamma)/dot(normal,u). Nonpositive denominators mean no forward intersection. In-range hits are passed through the frozen lookup and combined with the fixed normalized weights. 2048-ray comparison uses the same table and same angular law without refitting, to assess sampling sensitivity.

Checks verify unit plane normals, point membership on the tilted plane, finite nonnegative signals, no unsupported near hits in the selected setups, and agreement with the model's signal API. Small positive/negative and Y/Z discrepancies arise from finite sampling and the abrupt range cutoff. These checks do not establish the true TCRT5000 angular response.

At 8.26 mm central distance, the 256-ray model gives approximately 0.45574 at 0 degrees, 0.45459 at 30 degrees, 0.43250 at 60 degrees and 0.43620 at 75 degrees. The increase after some steep tilts is possible because parts of the wall move closer, and the fitted distance response is not monotonic over its full range. Do not impose monotonic decrease as a correctness requirement.

Across both tilt axes and all selected distances, the maximum 256-vs-2048 absolute difference is approximately 0.0064 signal units (about 0.64% of a unit peak, not a relative percentage of each reading). Cutoff-driven small steps remain visible. This is a useful initial numerical comparison, not proof of convergence for thin objects or occlusion boundaries.

Artifacts: comparison.png/svg, tilt-sweep.csv and report.json. Reproduce from project root:

```bash
python "sensor model/test_whole_sensor_tilts.py" --fit-dir results/sensor-model/whole-sensor-fit-256 --output-dir results/sensor-model/whole-sensor-tilt-256
```
