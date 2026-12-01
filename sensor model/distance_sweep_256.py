"""Analytic 256-ray flat-wall benchmark for the provisional HeRo IR model.

Exact infinite-plane geometry; not a Genesis physics-engine integration test.
No scaling correction, extrapolation, noise, or ADC conversion is applied.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys

os.environ.setdefault('MPLCONFIGDIR', '/tmp/hero-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study-dir', type=Path, default=Path.home() / 'Documents/Robotics-projects/Hero-Navigation-Study')
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(args.study_dir / 'sensor model'))
    from tcrt5000_response import DistanceResponse
    model = DistanceResponse.from_csv(args.study_dir / 'sensor model/data/tcrt5000-distance-response.csv')
    lo, hi = model.distances_mm[0], model.distances_mm[-1]
    n, threshold = 256, .05
    tilt = math.radians(13.5)
    alpha_max = math.radians(16) * math.sqrt(math.log2(1 / threshold))
    beta_max = math.radians(30) * math.sqrt(math.log2(1 / threshold))
    # Deterministic equal-area golden-angle sampling of a spherical cap.
    j = np.arange(n)
    cos_alpha = 1 - ((j + .5) / n) * (1 - math.cos(alpha_max))
    sin_alpha = np.sqrt(1 - cos_alpha**2)
    phi = j * math.pi * (3 - math.sqrt(5))
    local = np.column_stack((cos_alpha, sin_alpha * np.cos(phi), sin_alpha * np.sin(phi)))
    rotation = np.array(((math.cos(tilt), -math.sin(tilt), 0),
                         (math.sin(tilt), math.cos(tilt), 0), (0, 0, 1)))
    directions = local @ rotation.T
    transmitter = np.array((0., -1.35, 0.))  # millimetres throughout this benchmark
    receiver = np.array((0., 1.35, 0.))
    receiver_axis = np.array((math.cos(tilt), -math.sin(tilt), 0.))
    alpha = np.arccos(np.clip(cos_alpha, -1, 1))
    emission = 2 ** (-(np.degrees(alpha) / 16)**2)
    q = np.full(n, 1 / n)
    np.testing.assert_allclose(np.linalg.norm(directions, axis=1), 1, atol=1e-14)
    np.testing.assert_allclose(q.sum(), 1, atol=1e-14)
    assert np.all(directions[:, 0] > 0)
    assert np.all(emission >= threshold)
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    distances = np.unique(np.r_[np.linspace(lo, hi, 301), model.distances_mm, [1., 5., 8.26, 10., 14.]])
    rows, all_rays = [], []
    for d in distances:
        # Wall front face is x=d, outward normal=(-1,0,0).
        t = (d - transmitter[0]) / directions[:, 0]
        points = transmitter + t[:, None] * directions
        np.testing.assert_allclose(points[:, 0], d, atol=1e-12)
        to_point = points - receiver
        receiver_distance = np.linalg.norm(to_point, axis=1)
        beta = np.arccos(np.clip((to_point / receiver_distance[:, None]) @ receiver_axis, -1, 1))
        reception = 2 ** (-(np.degrees(beta) / 30)**2)
        receiver_accept = beta <= beta_max
        in_range = (t >= lo) & (t <= hi)
        too_close = t < lo
        # The full open segment from either optical origin to a wall point is
        # in x<d: no intervening geometry, hence all return paths are clear.
        visibility = np.ones(n, dtype=bool)
        incidence_cosine = directions[:, 0]
        f = np.zeros(n)
        for k in np.flatnonzero(in_range):
            f[k] = model(float(t[k]))
        angular = q * emission * reception * incidence_cosine * receiver_accept * visibility
        contribution = angular * f
        raw = float(contribution.sum())
        reference = model(float(d))
        rows.append(dict(wall_distance_mm=float(d), datasheet_response=reference,
                         raw_signal=raw, ratio_to_datasheet=raw/reference,
                         receiver_accepted_rays=int(receiver_accept.sum()),
                         range_accepted_rays=int(in_range.sum()),
                         contributing_rays=int((receiver_accept & in_range).sum()),
                         too_close_rays=int(too_close.sum()),
                         optical_factor_without_range_cutoff=float(angular.sum())))
        for k in range(n):
            all_rays.append(dict(wall_distance_mm=float(d), ray=int(k),
                direction_x=float(directions[k, 0]), direction_y=float(directions[k, 1]), direction_z=float(directions[k, 2]),
                hit_x_mm=float(points[k, 0]), hit_y_mm=float(points[k, 1]), hit_z_mm=float(points[k, 2]),
                transmitter_distance_mm=float(t[k]), receiver_distance_mm=float(receiver_distance[k]),
                alpha_deg=float(np.degrees(alpha[k])), beta_deg=float(np.degrees(beta[k])),
                incidence_deg=float(np.degrees(np.arccos(incidence_cosine[k]))),
                emission=float(emission[k]), reception=float(reception[k]),
                receiver_accept=bool(receiver_accept[k]), range_accept=bool(in_range[k]),
                visibility=1, contribution=float(contribution[k])))
    assert all(r['too_close_rays'] == 0 for r in rows)
    assert all(math.isfinite(r['raw_signal']) and r['raw_signal'] >= 0 for r in rows)
    # Pure normalized averaging reproduces f(d); extra factors are deliberately
    # not normalized away and cannot silently be counted as calibrated.
    np.testing.assert_allclose(sum(q * .8), .8, atol=1e-14)
    for filename, values in [('sweep.csv', rows), ('per-ray.csv', all_rays)]:
        with (out / filename).open('w', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(values[0]))
            writer.writeheader(); writer.writerows(values)
    x = np.array([r['wall_distance_mm'] for r in rows])
    ref = np.array([r['datasheet_response'] for r in rows])
    raw = np.array([r['raw_signal'] for r in rows])
    ix_ref, ix_raw = int(np.argmax(ref)), int(np.argmax(raw))
    report = dict(n_rays=n, sampling='deterministic equal-solid-angle golden-angle cap',
        scene='isolated sensor and infinite opaque wall x=d; analytic intersections, not Genesis',
        geometry_units='mm', transmitter_origin_mm=transmitter.tolist(), receiver_origin_mm=receiver.tolist(),
        geometry_status='adopted provisional point offsets, not physical calibration',
        tilt_deg=13.5, angular_threshold=threshold,
        transmitter_half_angle_deg=math.degrees(alpha_max), receiver_half_angle_deg=math.degrees(beta_max),
        wall_distance_convention='sensor optical-face midpoint to plane, along sensor +X',
        response_distance_convention='transmitter-to-hit Euclidean distance',
        response_domain_mm=[lo, hi], distance_policy='outside maximum contributes zero; below minimum unsupported',
        reference_scaling='none; C=1', sweep_positions=len(rows),
        checks_passed=['unit directions', 'normalized sampling weights', 'forward rays', 'wall intersections', 'finite nonnegative outputs', 'no unsupported near-range rays'],
        datasheet_peak=rows[ix_ref], raw_peak=rows[ix_raw],
        rmse=float(np.sqrt(np.mean((raw-ref)**2))),
        key_distances=[min(rows, key=lambda r: abs(r['wall_distance_mm']-d)) for d in [lo, 1, 2.3841059602649004, 5, 8.26, 10, 14, hi]],
        limitations=['Per-ray use of whole-sensor f is an unvalidated hypothesis.',
            'Inward tilt and separated origins change optical overlap with wall distance.',
            'Applying range cutoff to oblique transmitter-to-hit distances causes edge loss before wall d reaches maximum.',
            'No occluders, material variation, finite target edges, housing geometry, floor, noise or ADC.',
            'This verifies the proposed equations, not physical sensor accuracy or Genesis raycasting.'])
    (out / 'report.json').write_text(json.dumps(report, indent=2)+'\n')
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True, layout='constrained')
    axes[0].plot(x, ref, color='#334155', label='Digitized datasheet f(wall distance)', lw=2)
    axes[0].plot(x, raw, color='#2563eb', label='256-ray raw sum (C = 1)', lw=2)
    axes[0].set(ylabel='Relative signal', title='Flat-wall distance sweep: proposed model vs reference')
    axes[0].legend(frameon=False)
    axes[1].plot(x, raw / ref, color='#7c3aed')
    axes[1].set(ylabel='Raw / reference', title='Ratio is not constant: one gain cannot correct the full curve')
    axes[2].plot(x, [r['receiver_accepted_rays'] for r in rows], label='Inside receiver cone', color='#dc2626')
    axes[2].plot(x, [r['contributing_rays'] for r in rows], label='Inside receiver cone AND distance range', color='#0f766e')
    axes[2].set(xlabel='Wall distance from sensor midpoint (mm)', ylabel='Ray count', ylim=(-5, 265))
    axes[2].legend(frameon=False)
    for ax in axes: ax.grid(alpha=.2)
    fig.supxlabel('Exact infinite-wall geometry • 256 fixed rays • no fitted scaling • adopted provisional optical offsets', fontsize=10)
    for ext in ['png', 'svg']: fig.savefig(out / ('comparison.'+ext), dpi=170)
    print(json.dumps({k: report[k] for k in ['sweep_positions', 'datasheet_peak', 'raw_peak', 'rmse', 'key_distances']}, indent=2))


if __name__ == '__main__':
    main()
