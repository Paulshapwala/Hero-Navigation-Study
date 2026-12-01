"""Test reference-ratio calibration using the saved N=256 ray geometry.

One-distance planar scenes only. No per-ray f(d) multiplication in G.
The half-wall test removes z<0 target surfaces; no reflecting blocker added.
"""
import argparse
import csv
import json
import math
import os
from collections import defaultdict
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR', '/tmp/hero-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input-dir',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    args=parser.parse_args()
    grouped=defaultdict(list)
    with (args.input_dir/'per-ray.csv').open() as h:
        for r in csv.DictReader(h):grouped[float(r['wall_distance_mm'])].append(r)
    with (args.input_dir/'sweep.csv').open() as h:
        original={float(r['wall_distance_mm']):r for r in csv.DictReader(h)}
    rows=[]
    eps=1e-12
    for d,rays in sorted(grouped.items()):
        assert len(rays)==256
        g=[];half=[]
        for r in rays:
            accepted=r['receiver_accept']=='True' and r['range_accept']=='True' and int(r['visibility'])==1
            value=(float(r['emission'])*float(r['reception'])*math.cos(math.radians(float(r['incidence_deg'])))/256) if accepted else 0.
            g.append(value)
            half.append(value if float(r['hit_z_mm'])>=0 else 0.)
        ref=sum(g); scene=sum(half); f=float(original[d]['datasheet_response'])
        supported=ref>eps
        ratio=scene/ref if supported else None
        rows.append(dict(wall_distance_mm=d,datasheet_response=f,G_reference=ref,G_half_wall=scene,
            full_wall_ratio=1. if supported else None,half_wall_ratio=ratio,
            full_wall_signal=f*(sum(g)/ref) if supported else None,
            half_wall_signal=f*ratio if supported else None,
            empty_scene_signal=0. if supported else None,
            original_uncorrected_signal=float(original[d]['raw_signal']),
            contributing_reference_rays=sum(v>0 for v in g),
            status='defined' if supported else 'undefined_zero_reference'))
    defined=[r for r in rows if r['status']=='defined']
    undefined=[r for r in rows if r['status']!='defined']
    errors=[abs(r['full_wall_signal']-r['datasheet_response']) for r in defined]
    assert max(errors)<1e-12
    assert all(0<=r['half_wall_ratio']<=1 for r in defined)
    assert all(r['half_wall_signal']<=r['full_wall_signal']+1e-12 for r in defined)
    assert all(r['empty_scene_signal']==0 for r in defined)
    assert undefined  # Existing point geometry/range policy has zero-support cases.
    out=args.output_dir;out.mkdir(parents=True,exist_ok=True)
    with (out/'sweep.csv').open('w',newline='') as h:
        w=csv.DictWriter(h,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    report=dict(n_rays=256,scene='analytic infinite wall and half-plane z>=0; reused exact saved ray intersections, not Genesis',
        formula='S = f(axial wall distance) * G_scene / G_reference',
        geometric_contribution='q*E*D*visibility*cos(incidence), with existing receiver and transmitter-path range acceptance',
        change_from_original='f is evaluated once per planar scene at axial wall distance, not separately at each ray path',
        normalization_reference='fixed full wall at the same distance; surviving scene rays are never renormalized',
        threshold=eps,positions=len(rows),defined_positions=len(defined),undefined_positions=len(undefined),
        defined_wall_distance_span_mm=[defined[0]['wall_distance_mm'],defined[-1]['wall_distance_mm']],
        zero_reference_distances_mm=[r['wall_distance_mm'] for r in undefined],
        max_full_wall_absolute_error=max(errors),
        at_8_26=next(r for r in rows if r['wall_distance_mm']==8.26),
        checks_passed=['full wall reproduces reference where denominator is positive',
            'half-wall contribution never exceeds reference', 'empty-scene response is zero where defined',
            'zero-reference cases remain undefined rather than forced to a value'],
        limitations=['Full-wall agreement is guaranteed by construction, not independent physical validation.',
            'Half wall is omitted surface coverage, not a second reflecting occluder.',
            'Only one axial wall distance; arbitrary multiple-distance scenes are not implemented.',
            'Zero or very small G_reference requires a model decision, not silent division or denominator replacement.',
            'Results near zero support may be highly sensitive to angular/range truncation and sampling.'])
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    x=np.array([r['wall_distance_mm'] for r in rows])
    def arr(key):return np.array([np.nan if r[key] is None else r[key] for r in rows])
    fig,axes=plt.subplots(3,1,figsize=(10,10),sharex=True,layout='constrained')
    axes[0].plot(x,arr('datasheet_response'),color='#334155',lw=3,label='Datasheet reference f(d)')
    axes[0].plot(x,arr('full_wall_signal'),color='#2563eb',ls='--',lw=2,label='Corrected full wall (overlaps reference)')
    axes[0].plot(x,arr('half_wall_signal'),color='#0f766e',lw=2,label='Corrected upper half-wall (z ≥ 0)')
    axes[0].plot(x,arr('original_uncorrected_signal'),color='#94a3b8',ls=':',label='Previous uncorrected N=256 model')
    axes[0].set(ylabel='Relative signal',title='N = 256: reference-ratio calibration for one-distance wall scenes')
    axes[0].legend(frameon=False,fontsize=9)
    axes[1].plot(x,arr('full_wall_ratio'),color='#2563eb',ls='--',label='Full wall / reference = 1')
    axes[1].plot(x,arr('half_wall_ratio'),color='#0f766e',label='Upper half-wall / reference')
    axes[1].axhline(.5,color='#94a3b8',ls=':')
    axes[1].set(ylabel='G scene / G reference',ylim=(-.03,1.1))
    axes[1].legend(frameon=False,fontsize=9)
    axes[2].plot(x,arr('G_reference'),color='#7c3aed',label='G reference (before division)')
    axes[2].set(ylabel='Reference geometric sum',xlabel='Axial wall distance from sensor midpoint (mm)')
    axes[2].legend(frameon=False,fontsize=9)
    # Shade bins around unsupported sample positions; explicitly retain gaps.
    for ax in axes:
        ax.grid(alpha=.2)
        for k,r in enumerate(rows):
            if r['status']=='defined':continue
            left=(x[k-1]+x[k])/2 if k else x[k]
            right=(x[k]+x[k+1])/2 if k+1<len(x) else x[k]
            ax.axvspan(left,right,color='#f59e0b',alpha=.18,lw=0)
    fig.supxlabel('Orange regions: correction undefined (G reference = 0). Full-wall agreement is imposed, not physical validation.',fontsize=10)
    for ext in ['png','svg']:fig.savefig(out/('comparison.'+ext),dpi=170)
    print(json.dumps({k:report[k] for k in ['defined_positions','undefined_positions','defined_wall_distance_span_mm','max_full_wall_absolute_error','at_8_26']},indent=2))

if __name__=='__main__':main()
