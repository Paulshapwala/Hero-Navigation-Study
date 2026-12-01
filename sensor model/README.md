# Sensor model

The TCRT5000 response functions, digitized data and sampled plots are grouped here. The physical model and limitations are described in the [sensor specification](../docs/sensor-model.md).

```text
sensor model/
├── README.md
├── tcrt5000_response.py
├── plot_tcrt5000_response.py
├── data/       # Samples, raw export, source image and provenance
└── plots/      # Response plots and numerical validation reports
```

From the project root with hero-nav activated:

```bash
python "sensor model/tcrt5000_response.py" 8.26 --angle-deg 60
python "sensor model/plot_tcrt5000_response.py"
```

Or enter this folder and run the scripts by filename. Both scripts resolve data/output paths relative to their own location, independently of the current directory. Python imports from tcrt5000_response work when running within this folder; this folder is not an installed Python package.

The current model returns dimensionless relative collector current. It uses piecewise-linear interpolation plus a provisional cosine incidence factor. It is defined only over the sampled interval, approximately 0.159–15.523 mm, and is not a validated model of HeRo's pulsed-drive electronics or 200 mm range.
