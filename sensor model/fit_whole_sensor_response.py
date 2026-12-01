"""Fit a nonnegative per-ray table for a single-origin, whole-sensor cone.

Analytic facing-wall bench, not Genesis. Misses contribute zero with fixed
normalized weights. Existing digitized whole-sensor response is not modified.
"""
import argparse
import csv
import json
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR', '/tmp/hero-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import lsq_linear


CONE_HALF_ANGLE_DEG=float(16*np.sqrt(np.log2(20)))


def ray_pattern(n=256, half_angle_deg=CONE_HALF_ANGLE_DEG, half_weight_deg=16.):
    j=np.arange(n)
    c=1-(j+.5)/n*(1-np.cos(np.deg2rad(half_angle_deg)))
    a=np.arccos(c); phi=j*np.pi*(3-np.sqrt(5))
    u=np.column_stack((c,np.sin(a)*np.cos(phi),np.sin(a)*np.sin(phi)))
    w=2**(-(np.rad2deg(a)/half_weight_deg)**2)
    return u,w/w.sum()


def lookup_matrix(distances,knots):
    """Linear interpolation basis; zero rows outside inclusive model domain."""
    v=np.asarray(distances).reshape(-1)
    B=np.zeros((len(v),len(knots)))
    valid=np.isfinite(v)&(v>=knots[0])&(v<=knots[-1])
    ix=np.flatnonzero(valid)
    left=np.clip(np.searchsorted(knots,v[ix],side='right')-1,0,len(knots)-2)
    fraction=(v[ix]-knots[left])/(knots[left+1]-knots[left])
    B[ix,left]=1-fraction;B[ix,left+1]=fraction
    return B


def wall_matrix(wall_distances,knots,rays,weights,incidence=False):
    paths=np.asarray(wall_distances)[:,None]/rays[None,:,0]
    B=lookup_matrix(paths,knots).reshape(len(wall_distances),len(weights),len(knots))
    factors=rays[:,0] if incidence else np.ones(len(weights))
    return np.einsum('ijk,j->ik',B,weights*factors)


def signal_from_hits(distances_mm,knots,kernel,weights,incidence_cosines=None):
    """Pass np.inf for a missed ray. Weights never change with detected hits."""
    d=np.asarray(distances_mm)
    if np.any(np.isfinite(d)&(d<knots[0])):
        raise ValueError('Too-close / unsupported hit; no invented signal assigned.')
    factors=np.ones_like(d) if incidence_cosines is None else np.asarray(incidence_cosines)
    if factors.shape!=d.shape or not np.all(np.isfinite(factors)):
        raise ValueError('Incidence cosines must be finite and match ray distances.')
    return float((weights*np.clip(factors,0,1)) @ (lookup_matrix(d,knots)@kernel))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--incidence',action='store_true',help='Include provisional cosine incidence and refit.')
    args=parser.parse_args()
    data=np.genfromtxt(args.data,delimiter=',',names=True)
    x,y=data['distance_mm'],data['relative_collector_current']
    # Table grid has fixed resolution, independent of fitting or validation split.
    knots=np.linspace(x[0],x[-1],81)
    prior=np.interp(knots,x,y)
    rays,weights=ray_pattern()
    A=wall_matrix(x,knots,rays,weights,args.incidence)
    np.testing.assert_allclose(np.linalg.norm(rays,axis=1),1,atol=1e-14)
    np.testing.assert_allclose(weights.sum(),1,atol=1e-14)
    # Fixed held-out digitized samples select regularization. This is numerical
    # validation within one published curve, not independent physical evidence.
    held=np.arange(2,len(x)-2,5)
    train=np.ones(len(x),dtype=bool);train[held]=False
    D=np.diff(np.eye(len(knots)),n=2,axis=0)
    penalties=np.vstack((np.eye(len(knots)),4*D))
    penalty_target=np.r_[prior,4*D@prior]
    trials=[]
    for lam in [1e-5,1e-4,1e-3,1e-2,1e-1,1.]:
        result=lsq_linear(np.vstack((A[train],np.sqrt(lam)*penalties)),
            np.r_[y[train],np.sqrt(lam)*penalty_target],bounds=(0,np.inf),tol=1e-10,max_iter=500)
        if not result.success:raise RuntimeError(result.message)
        trials.append((float(np.sqrt(np.mean((A[held]@result.x-y[held])**2))),lam,result))
    score,lam,held_fit=min(trials,key=lambda item:item[0])
    result=lsq_linear(np.vstack((A,np.sqrt(lam)*penalties)),
        np.r_[y,np.sqrt(lam)*penalty_target],bounds=(0,np.inf),tol=1e-10,max_iter=500)
    if not result.success:raise RuntimeError(result.message)
    h=result.x
    dense=np.linspace(x[0],x[-1],501)
    Ad=wall_matrix(dense,knots,rays,weights,args.incidence)
    reference=np.interp(dense,x,y);pred=Ad@h;baseline=Ad@prior
    # Functional checks: empty scene, partial visibility and too-close handling.
    assert signal_from_hits(np.full(256,np.inf),knots,h,weights)==0
    paths=8.26/rays[:,0]
    incidence=rays[:,0] if args.incidence else None
    full=signal_from_hits(paths,knots,h,weights,incidence)
    partial=paths.copy();partial[rays[:,2]<0]=np.inf
    half=signal_from_hits(partial,knots,h,weights,incidence)
    assert 0<=half<=full
    try:signal_from_hits(np.full(256,x[0]/2),knots,h,weights)
    except ValueError:pass
    else:raise AssertionError('Unsupported close distances must be explicit.')
    np.testing.assert_allclose(full,(wall_matrix([8.26],knots,rays,weights,args.incidence)@h)[0],atol=1e-12)
    np.testing.assert_allclose(signal_from_hits(np.full(256,8.26),knots,h,weights),np.interp(8.26,knots,h),atol=1e-12)
    test_hits=np.full(256,8.26)
    normal_signal=signal_from_hits(test_hits,knots,h,weights,np.ones(256))
    np.testing.assert_allclose(signal_from_hits(test_hits,knots,h,weights,np.full(256,.5)),.5*normal_signal,atol=1e-12)
    assert signal_from_hits(test_hits,knots,h,weights,np.zeros(256))==0
    assert signal_from_hits(test_hits,knots,h,weights,-np.ones(256))==0
    out=args.output_dir;out.mkdir(parents=True,exist_ok=True)
    def write_csv(name,header,values):
        with (out/name).open('w',newline='') as file:
            w=csv.writer(file);w.writerow(header);w.writerows(values)
    write_csv('per-ray-response.csv',['distance_mm','fitted_per_ray_response','prior_from_datasheet'],zip(knots,h,prior))
    write_csv('rays.csv',['ux','uy','uz','normalized_weight'],np.column_stack((rays,weights)))
    write_csv('wall-sweep.csv',['wall_distance_mm','datasheet_reference','before_fit','after_fit'],zip(dense,reference,baseline,pred))
    write_csv('sample-fit.csv',['distance_mm','datasheet','fitted','held_out_during_selection'],zip(x,y,A@h,[i in held for i in range(len(x))]))
    mask=(dense>=1)&(dense<=12)
    report=dict(model='whole-sensor single-origin weighted signal aggregation',n_rays=256,
        cone_half_angle_deg=CONE_HALF_ANGLE_DEG,angular_weight_half_angle_deg=16.,
        angular_note='Chosen effective whole-sensor parameters; not independently calibrated field of view.',
        pose='optical midpoint origin, +X outward; no separate emitter/receiver tilt',
        incidence_enabled=args.incidence,
        incidence_note='Provisional diffuse-surface cosine assumption; not measured TCRT5000 angular response.',
        output_rule='sum(w_j*h(hit_distance_j)*max(0,cos(theta_j)))' if args.incidence else 'sum(w_j*h(hit_distance_j))',
        miss_policy='missed/beyond-range rays contribute zero without renormalization',
        range_mm=[float(x[0]),float(x[-1])],kernel_knots=81,
        fit='nonnegative least squares; prior and curvature penalties on deviation from digitized response',
        selected_regularization=lam,selection_heldout_indices=held.tolist(),
        heldout_rmse_before_final_refit=score,
        candidates=[dict(regularization=l,heldout_rmse=s) for s,l,_ in trials],
        final_refit='uses all 31 digitized samples after regularization selection',
        sample_rmse=float(np.sqrt(np.mean((A@h-y)**2))),
        dense_reference_rmse_before=float(np.sqrt(np.mean((baseline-reference)**2))),
        dense_reference_rmse_after=float(np.sqrt(np.mean((pred-reference)**2))),
        dense_1_to_12mm_rmse_after=float(np.sqrt(np.mean((pred[mask]-reference[mask])**2))),
        max_kernel_value=float(h.max()),
        endpoint=dict(wall_distance_mm=float(x[-1]),reference=float(y[-1]),prediction=float(pred[-1]),
            reason='all finite off-axis rays exceed the hard slant-distance cutoff; no table fit can recover this endpoint'),
        at_8_26=dict(reference=float(np.interp(8.26,x,y)),full=full,half_visible=half,empty=0.),
        checks_passed=['unit rays','fixed normalized weights','matrix vs direct signal agreement','misses zero',
            'partial scene loses contributions','too-close explicitly unsupported','nonnegative fitted kernel',
            'incidence normal=1, 60deg=0.5, grazing/back-facing=0'],
        limitations=['analytic facing wall only, not Genesis or physical validation',
            'held-out samples come from the same digitized curve',
            'per-ray kernel is a fitted numerical function, not a measured TCRT5000 property',
            'finite-range endpoint is structurally incompatible with nonzero datasheet endpoint',
            'tilted walls and multi-distance scenes need subsequent testing'])
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    fig,axes=plt.subplots(3,1,figsize=(10,10),layout='constrained')
    axes[0].plot(dense,reference,color='#334155',lw=2,label='Digitized whole-sensor reference')
    axes[0].plot(dense,baseline,color='#94a3b8',ls=':',label='Before fit: datasheet curve used per ray')
    axes[0].plot(dense,pred,color='#2563eb',lw=2,label='After fit: weighted per-ray signals')
    axes[0].scatter(x[held],y[held],facecolors='none',edgecolors='#ea580c',s=45,label='Held out during regularization selection')
    axes[0].set(xlabel='Axial wall distance (mm)',ylabel='Relative signal',title='N=256: facing-wall refit'+(' with cosine incidence' if args.incidence else ''))
    axes[0].legend(frameon=False,fontsize=9)
    axes[1].plot(dense,pred-reference,color='#7c3aed');axes[1].axhline(0,color='#94a3b8',ls=':')
    axes[1].set(xlabel='Axial wall distance (mm)',ylabel='Prediction − reference',title='Residual error (hard range cutoff retained)')
    axes[2].plot(knots,prior,color='#334155',label='Datasheet curve (prior)')
    axes[2].plot(knots,h,color='#0f766e',label='Fitted per-ray response h')
    axes[2].set(xlabel='Ray path distance (mm)',ylabel='Relative per-ray response',title='Fitted table: a numerical kernel, not a measured individual-ray response')
    axes[2].legend(frameon=False,fontsize=9)
    for ax in axes:ax.grid(alpha=.2)
    fig.supxlabel('Fixed normalized angular weights • misses = zero • no separate transmitter/receiver factors',fontsize=10)
    for ext in ['png','svg']:fig.savefig(out/('comparison.'+ext),dpi=170)
    print(json.dumps({k:report[k] for k in ['selected_regularization','heldout_rmse_before_final_refit','sample_rmse','dense_reference_rmse_before','dense_reference_rmse_after','dense_1_to_12mm_rmse_after','max_kernel_value','endpoint','at_8_26']},indent=2))

if __name__=='__main__':main()
