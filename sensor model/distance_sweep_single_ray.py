"""N=1 on-axis diagnostic using the same geometry as the 256-ray sweep."""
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
    parser.add_argument('--study-dir', type=Path, default=Path.home()/'Documents/Robotics-projects/Hero-Navigation-Study')
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(args.study_dir/'sensor model'))
    from tcrt5000_response import DistanceResponse
    f = DistanceResponse.from_csv(args.study_dir/'sensor model/data/tcrt5000-distance-response.csv')
    lo, hi = f.distances_mm[0], f.distances_mm[-1]
    tilt = math.radians(13.5)
    direction = np.array([math.cos(tilt), math.sin(tilt), 0.])
    origin = np.array([0., -1.35, 0.])
    receiver = np.array([0., 1.35, 0.])
    receiver_axis = np.array([math.cos(tilt), -math.sin(tilt), 0.])
    distances = np.unique(np.r_[np.linspace(lo, hi, 601), f.distances_mm, 8.26])
    rows = []
    for d in distances:
        t = d/direction[0]
        point = origin + t*direction
        v = point-receiver
        beta = math.degrees(math.acos(float(np.clip(receiver_axis @ (v/np.linalg.norm(v)), -1, 1))))
        reception = 2**(-(beta/30)**2)
        receiver_ok = reception >= .05
        range_ok = bool(lo <= t <= hi)
        path_response = f(float(t)) if range_ok else 0.
        # N=1, q=1, alpha=0, E=1, clear visibility, cos(theta)=cos(13.5 degrees).
        signal = path_response*reception*direction[0] if receiver_ok else 0.
        rows.append(dict(wall_distance_mm=float(d), reference=f(float(d)),
            transmitter_path_mm=float(t), path_distance_only=path_response,
            beta_deg=beta, receiver_sensitivity=reception,
            receiver_accepted=receiver_ok, range_accepted=range_ok, full_signal=float(signal)))
    np.testing.assert_allclose(np.linalg.norm(direction), 1, atol=1e-14)
    assert all(abs((origin+r['transmitter_path_mm']*direction)[0]-r['wall_distance_mm']) < 1e-12 for r in rows)
    out=args.output_dir; out.mkdir(parents=True, exist_ok=True)
    with (out/'sweep.csv').open('w', newline='') as h:
        writer=csv.DictWriter(h, fieldnames=list(rows[0])); writer.writeheader();writer.writerows(rows)
    peak_ref=max(rows,key=lambda r:r['reference']);peak_full=max(rows,key=lambda r:r['full_signal'])
    report=dict(n_rays=1, ray_selection='Exactly on transmitter optical axis; not a representative replacement for full-cone quadrature',
        units='mm', origin=origin.tolist(), receiver=receiver.tolist(), ray_direction=direction.tolist(),
        alpha_deg=0, q=1, emission=1, incidence_deg=13.5, visibility=1,
        wall_distance='sensor-midpoint axial separation', lookup_distance='transmitter-to-hit Euclidean path',
        threshold=.05, distance_domain_mm=[lo,hi], C=1, geometry='analytic infinite wall, not Genesis',
        positions=len(rows), reference_peak=peak_ref, full_peak=peak_full,
        at_8_26=next(r for r in rows if r['wall_distance_mm']==8.26),
        interpretation='Evaluating f(d) alone reproduces the interpolated reference by definition. Full ray includes receiver, incidence, and path-distance/cutoff effects.')
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    x=np.array([r['wall_distance_mm'] for r in rows])
    fig,axes=plt.subplots(2,1,figsize=(10,7.5),sharex=True,layout='constrained')
    axes[0].plot(x,[r['reference'] for r in rows],color='#334155',lw=2,label='Distance-only f(wall distance): reference by construction')
    axes[0].plot(x,[r['path_distance_only'] for r in rows],color='#ea580c',lw=1.8,ls='--',label='Distance-only f(ray path), with range cutoff')
    axes[0].plot(x,[r['full_signal'] for r in rows],color='#2563eb',lw=2,label='Full single-ray response (no fitted gain)')
    axes[0].set(ylabel='Relative signal',title='N = 1: one ray along the transmitter optical axis')
    axes[0].legend(frameon=False,fontsize=9)
    axes[1].plot(x,[r['receiver_sensitivity'] for r in rows],color='#dc2626',lw=2,label='Receiver sensitivity D(beta)')
    axes[1].axhline(.05,color='#64748b',ls=':',label='Receiver acceptance threshold = 0.05')
    axes[1].axhline(math.cos(tilt),color='#0f766e',ls='--',label='Incidence factor = cos(13.5°)')
    axes[1].set(ylabel='Multiplicative factor',xlabel='Wall distance from sensor midpoint (mm)',ylim=(-.02,1.05))
    axes[1].legend(frameon=False,fontsize=9)
    for ax in axes:ax.grid(alpha=.2)
    fig.supxlabel('Same provisional geometry and cutoffs as N=256; exact wall intersections; C=1.',fontsize=10)
    for ext in ['png','svg']:fig.savefig(out/('comparison.'+ext),dpi=170)
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
