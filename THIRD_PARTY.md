# Third-party provenance

## HeRo robot resources

The provisional URDF and visual meshes in hero-model/ were assembled/exported using resources from the HeRo project by VERLab: https://github.com/verlab/hero_common . Local source checkout: hero_common/ (excluded from this repository). The included proxy geometry and mounting parameters remain provisional; this repository does not claim to be an official HeRo simulator.

The upstream README labels its licence Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International, while its licence URL points to https://creativecommons.org/licenses/by-nc-nd/4.0/ . This inconsistency is preserved here rather than choosing or replacing the upstream terms. Upstream-derived assets retain their applicable rights and restrictions. No new blanket licence is applied to them by this initial repository snapshot.

## Sensor reference data

The digitized distance-response samples and retained source figure are derived from Vishay TCRT5000/TCRT5000L datasheet Figure 9: https://www.vishay.com/docs/83760/tcrt5000.pdf . Conditions shown are I_F=20 mA and V_CE=10 V. The samples are approximate graph readings, not physical HeRo measurements. Vishay retains rights in its source documents and figures.

## Software and modelling references

- Genesis: https://github.com/Genesis-Embodied-AI/Genesis . Used as the simulation engine; not vendored.
- Webots DistanceSensor: https://github.com/cyberbotics/webots/blob/master/src/webots/nodes/WbDistanceSensor.cpp . Conceptual reference for cone sampling, normalized angular weights and lookup-table modelling. This project uses weighted signal aggregation, a fitted numerical kernel and a provisional cosine-incidence factor; it does not claim to reproduce the exact Webots implementation.
- Benet et al. (2002), Using infrared sensors for distance measurement in mobile robots, DOI: https://doi.org/10.1016/S0921-8890(02)00271-3 . Motivation for a diffuse-incidence approximation; the paper does not validate this TCRT5000 model.

Dependencies retain their own licences. The environment, dependency source trees and local upstream repository are excluded from this commit.
