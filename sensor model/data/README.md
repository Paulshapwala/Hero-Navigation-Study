# TCRT5000 distance response digitization

Digitized manually in WebPlotDigitizer on 4 November 2026 from the supplied image of Vishay TCRT5000 Figure 9, Relative Collector Current vs. Distance. Source: https://www.vishay.com/docs/83760/tcrt5000.pdf . Conditions printed on graph: V_CE = 10 V, I_F = 20 mA; reflecting card target.

The CSV contains 31 approximate readings of the published line, not raw experimental measurements. Linear axis calibration used X = 0 and 8 mm, Y = 0 and 1.2. More points were sampled near the rise and peak. No extrapolated points were added at zero or 16 mm. Numerical export precision is not measurement accuracy; no digitization uncertainty has been quantified.

Columns: distance_mm (millimetres), relative_collector_current (dimensionless normalized response, not amperes or ADC counts). The maximum sampled response is approximately 0.997 at 2.384 mm. Sampled interval is approximately 0.159 to 15.523 mm. Piecewise-linear interpolation is implemented in tcrt5000_response.py. Distances outside this interval raise ValueError: this denotes an undefined model, not a physical no-detection state.

Files: tcrt5000-distance-response.csv has headers; tcrt5000-wpd-raw.csv preserves the original browser export; tcrt5000-figure9-source.png is the input graph; tcrt5000-digitization-review.jpg shows the selected points over the curve.

This dataset does not represent or validate HeRo's pulsed-drive electronics or its advertised 200 mm range. Angular response now uses a provisional cosine assumption. Electrical scaling, saturation, measurement timing and detection rules remain separate modelling decisions.

## Use the interpolation

From the project folder with hero-nav activated:

```bash
python "sensor model/tcrt5000_response.py" 8.26
python "sensor model/plot_tcrt5000_response.py"
```

Python API:

# When running Python from the sensor model folder:

```python
from tcrt5000_response import DistanceResponse
response = DistanceResponse.from_csv()
relative_current = response(8.26)  # millimetres, returns about 0.462302
```

The plotting script verifies every knot, 90 interior weighted values, interval bounds, six invalid/outside inputs and agreement with NumPy interpolation at 1500 distances. Results are in sensor model/plots/. These checks verify numerical implementation, not physical accuracy. Response remains relative current; a provisional cosine incidence factor is implemented, while ADC conversion is not.

## Provisional incidence model

See [sensor model specification](../../docs/sensor-model.md). Use `model(distance_mm, incidence_angle_deg=60)` or `python "sensor model/tcrt5000_response.py" 8.26 --angle-deg 60`. The assumed factor max(0, cos(theta)) is applied after distance interpolation. Angles must be finite and between 0 and 180 degrees; angles at or above 90 degrees yield exactly zero for a valid modelled distance. This describes incidence, not sensor field of view. Numerical checks are in sensor model/plots/angle-validation.json.
