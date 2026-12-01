"""Tilt an infinite wall about its fixed central-axis intersection.

Uses the frozen whole-sensor fitted kernel; analytic geometry, not Genesis.
"""
import argparse
import csv
import json
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/hero-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from fit_whole_sensor_response import ray_pattern, signal_from_hits


def evaluate(d,angle,axis,rays,weights,knots,h,incidence=False):
    a=np.deg2rad(angle)
    normal=np.array([np.cos(a),np.sin(a) if axis=='Z' else 0.,-np.sin(a) if axis=='Y' else 0.])
    denominator=rays@normal
    forward=denominator>1e-12
    paths=np.full(len(rays),np.inf)
    paths[forward]=d*normal[0]/denominator[forward]
    # Unit normals and exact ray-plane intersection checks.
    np.testing.assert_allclose(np.linalg.norm(normal),1,atol=1e-14)
    if forward.any():
        points=paths[forward,None]*rays[forward]
        np.testing.assert_allclose(points@normal,d*normal[0],atol=1e-10,rtol=1e-12)
    close=forward&(paths<knots[0])
    valid=forward&(paths>=knots[0])&(paths<=knots[-1])
    per_ray=np.zeros(len(rays))
    per_ray[valid]=np.interp(paths[valid],knots,h)
    factors=np.clip(denominator,0,1) if incidence else np.ones(len(weights))
    value=None if close.any() else float((weights*factors)@per_ray)
    return dict(signal=value,valid_rays=int(valid.sum()),miss_or_away_rays=int((~forward).sum()),
                beyond_range_rays=int((forward&(paths>knots[-1])).sum()),too_close_rays=int(close.sum())),paths


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--fit-dir',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--baseline-dir',type=Path,help='Previous no-incidence tilt sweep for comparison.')
    args=p.parse_args()
    table=np.genfromtxt(args.fit_dir/'per-ray-response.csv',delimiter=',',names=True)
    knots,h=table['distance_mm'],table['fitted_per_ray_response']
    fit_report=json.loads((args.fit_dir/'report.json').read_text())
    incidence=fit_report.get('incidence_enabled',False)
    patterns={n:ray_pattern(n) for n in [256,2048]}
    distances=[1.,2.3841059602649004,5.,8.26,12.]
    angles=np.linspace(-75,75,301)
    rows=[]
    for axis in ['Z','Y']:
        for d in distances:
            for angle in angles:
                results={}
                for n,(rays,w) in patterns.items():
                    result,paths=evaluate(d,float(angle),axis,rays,w,knots,h,incidence)
                    assert result['too_close_rays']==0
                    assert result['signal'] is not None and result['signal']>=0
                    results[n]=result
                    if n==256 and angle in [-60.,0.,60.]:
                        factors=np.divide(d*np.cos(np.deg2rad(angle)),paths,out=np.zeros_like(paths),where=np.isfinite(paths)) if incidence else None
                        np.testing.assert_allclose(result['signal'],signal_from_hits(paths,knots,h,w,factors),atol=1e-12)
                rows.append(dict(tilt_axis=axis,central_distance_mm=d,tilt_deg=float(angle),
                    signal_256=results[256]['signal'],signal_2048=results[2048]['signal'],
                    difference=results[256]['signal']-results[2048]['signal'],
                    **{k:v for k,v in results[256].items() if k!='signal'}))
    def group(axis,d):return [r for r in rows if r['tilt_axis']==axis and r['central_distance_mm']==d]
    summaries=[]
    for d in distances:
        z,y=group('Z',d),group('Y',d)
        summaries.append(dict(distance_mm=d,
            at_degrees=[r for r in z if r['tilt_deg'] in [0.,30.,60.,75.]],
            max_256_vs_2048_absolute_difference=max(abs(r['difference']) for r in z+y),
            max_opposite_tilt_difference=max(abs(z[k]['signal_256']-z[-k-1]['signal_256']) for k in range(len(z))),
            max_Z_vs_Y_difference=max(abs(a['signal_256']-b['signal_256']) for a,b in zip(z,y)),
            max_adjacent_half_degree_signal_step=max(abs(z[k+1]['signal_256']-z[k]['signal_256']) for k in range(len(z)-1))))
    report=dict(scene='analytic infinite opaque plane; no other geometry, no Genesis',
        model='frozen single-origin whole-sensor fitted table; no E/D multipliers and no reference ratio',
        incidence_enabled=incidence,incidence_rule='max(0,dot(plane_normal_toward_wall,ray_direction))' if incidence else 'none',
        incidence_status='Chosen diffuse-surface approximation; not measured TCRT5000 angular response.',
        n_rays=256,comparison_n_rays=2048,comparison_note='same fitted table; denser angular quadrature only, no refit',
        distances_mm=distances,tilt_degrees=[-75,75],tilt_step_degrees=.5,axes=['Z','Y'],
        distance_definition='wall rotates about (d,0,0); central ray still hits at d; perpendicular plane distance is d*cos(tilt)',
        intersection='t_j = d*cos(tilt) / dot(normal, ray_direction); nonpositive denominator is a miss',
        range_mm=[float(knots[0]),float(knots[-1])],summaries=summaries,
        checks_passed=['ray-plane intersections','unit plane normals','finite nonnegative signals',
            'no below-minimum hits in tested configurations','independent interpolation agrees with signal API'],
        interpretation=['tilt changes ray distances and which rays remain in range',
            'nonmonotonic signal is possible because h is nonmonotonic and a tilted wall can bring some parts closer',
            'positive/negative tilt and Y/Z sweeps should agree approximately for rotational symmetry; deviations quantify finite sampling',
            'no physical angular-response measurements are available for comparison'])
    out=args.output_dir;out.mkdir(parents=True,exist_ok=True)
    with (out/'tilt-sweep.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    fig,axes=plt.subplots(3,1,figsize=(10,10),sharex=True,layout='constrained')
    colors=['#7c3aed','#ea580c','#0f766e','#2563eb','#be185d']
    for d,color in zip(distances,colors):
        r=group('Z',d);a=[v['tilt_deg'] for v in r]
        axes[0].plot(a,[v['signal_256'] for v in r],color=color,label=f'{d:.3g} mm centre distance')
        axes[0].plot(a,[v['signal_2048'] for v in r],color=color,ls=':',alpha=.6)
        axes[2].plot(a,[v['difference'] for v in r],color=color)
    r=group('Z',8.26)
    axes[1].plot(angles,[v['valid_rays'] for v in r],color='#0f766e',label='Contributing rays')
    axes[1].plot(angles,[v['beyond_range_rays'] for v in r],color='#ea580c',label='Beyond maximum path length')
    axes[1].plot(angles,[v['miss_or_away_rays'] for v in r],color='#64748b',label='No forward wall intersection')
    axes[0].set(ylabel='Relative signal',title='Tilted wall: '+('cosine incidence, refitted kernel frozen' if incidence else 'fixed central-axis distance, fitted table unchanged'))
    axes[0].legend(frameon=False,fontsize=9)
    axes[1].set(ylabel='Ray count (N=256)',title='Acceptance counts for central distance 8.26 mm')
    axes[1].legend(frameon=False,fontsize=9)
    if args.baseline_dir:
        with (args.baseline_dir/'tilt-sweep.csv').open() as f:
            baseline=[v for v in csv.DictReader(f) if v['tilt_axis']=='Z' and float(v['central_distance_mm'])==8.26]
        axes[1].clear()
        axes[1].plot([float(v['tilt_deg']) for v in baseline],[float(v['signal_256']) for v in baseline],color='#64748b',ls='--',label='Previous model: no incidence factor')
        axes[1].plot(angles,[v['signal_256'] for v in r],color='#2563eb',label='Cosine incidence + refitted table')
        axes[1].set(ylabel='Relative signal',title='Before / after at fixed central distance 8.26 mm')
        axes[1].legend(frameon=False,fontsize=9)
    axes[2].set(ylabel='Signal: 256 − 2048 rays',xlabel='Wall tilt from facing orientation, about Z (degrees)',title='Sampling sensitivity; 2048-ray comparison uses no refit')
    axes[2].axhline(0,color='#94a3b8',ls=':')
    for ax in axes:ax.grid(alpha=.2)
    fig.supxlabel('Solid: 256 rays • dotted: 2048 rays • range cutoff retained • analytic test, not physical validation',fontsize=10)
    for ext in ['png','svg']:fig.savefig(out/('comparison.'+ext),dpi=170)
    print(json.dumps(summaries,indent=2))

if __name__=='__main__':main()
