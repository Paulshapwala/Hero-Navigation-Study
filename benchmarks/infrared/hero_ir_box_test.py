"""Exercise the frozen eight-sensor IR baseline with two small Genesis boxes."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys
os.environ.setdefault('NUMBA_CACHE_DIR','/tmp/hero-numba')
os.environ.setdefault('MPLCONFIGDIR','/tmp/hero-matplotlib')
import genesis as gs
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def box_hits(origin,rays,centre,R,size):
    """Independent oriented-box slab intersection for signal verification."""
    origin=(origin-centre)@R;u=rays@R
    with np.errstate(divide='ignore',invalid='ignore'):
        t1=(-size/2-origin)/u;t2=(size/2-origin)/u
    parallel=np.abs(u)<1e-14
    outside=parallel&(np.abs(origin)>size/2)
    near=np.minimum(t1,t2);far=np.maximum(t1,t2)
    near[parallel]=-np.inf;far[parallel]=np.inf
    enter=np.max(near,axis=1);leave=np.min(far,axis=1)
    valid=(leave>=enter)&(enter>1e-10)&(~outside.any(axis=1))
    distances=np.where(valid,enter,np.inf)
    normals=np.zeros_like(u)
    k=np.flatnonzero(valid);axis=np.argmax(near[k],axis=1)
    normals[k,axis]=-np.sign(u[k,axis])
    return distances,normals@R.T


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--project-dir',type=Path,default=Path(__file__).resolve().parents[2])
    p.add_argument('--output-dir',type=Path)
    p.add_argument('--viewer',action='store_true',help='Show the box sweeps and hold the final scene.')
    args=p.parse_args()
    sys.path.insert(0,str(args.project_dir/'sensor model'))
    from genesis_ir import GenesisIRBank,InitialIRModel,as_numpy,rotation_from_quat
    model=InitialIRModel();cfg=json.loads((args.project_dir/'hero-model/sensors.json').read_text())
    out=args.output_dir or args.project_dir/'results/sensor-model/genesis-box-v1'
    gs.init(backend=gs.cpu,logging_level='warning')
    scene=gs.Scene(sim_options=gs.options.SimOptions(dt=.01,gravity=(0,0,0)),
        rigid_options=gs.options.RigidOptions(enable_self_collision=False),show_viewer=args.viewer,
        viewer_options=gs.options.ViewerOptions(camera_pos=(.12,-.12,.16),camera_lookat=(.02,.015,.058),camera_fov=35))
    scene.add_entity(gs.morphs.Plane())
    robot=scene.add_entity(gs.morphs.URDF(file=str(args.project_dir/'hero-model/hero.urdf'),fixed=True,
        pos=cfg['frames']['nominal_spawn_base_link_xyz_m'],merge_fixed_links=True,
        links_to_keep=[s['frame'] for s in cfg['sensors']]))
    size=np.array([.004,.004,.020])
    target=scene.add_entity(gs.morphs.Box(size=tuple(size),pos=(1,0,.06),fixed=True),
        surface=gs.surfaces.Default(color=(.2,.6,.9)))
    blocker=scene.add_entity(gs.morphs.Box(size=tuple(size),pos=(2,0,.06),fixed=True),
        surface=gs.surfaces.Default(color=(.95,.4,.1)))
    scene.build();bank=GenesisIRBank(scene,robot,cfg,model)
    names=[name for name,_ in bank.sensors]
    p6=robot.get_link('sensor_p6');origin=as_numpy(p6.get_pos()).reshape(3)
    R6=rotation_from_quat(as_numpy(p6.get_quat()))
    target_ids={g.idx for g in target.geoms};blocker_ids={g.idx for g in blocker.geoms}
    poses={};records=[];snapshots=[];errors=[]

    def set_box(entity,pos,yaw=0.):
        entity.set_pos(pos);entity.set_quat((math.cos(yaw/2),0,0,math.sin(yaw/2)))
        c,s=math.cos(yaw),math.sin(yaw)
        poses[id(entity)]=(np.asarray(pos),np.array([[c,-s,0],[s,c,0],[0,0,1]]))

    def measure(phase,coordinate,value):
        if args.viewer and not scene.viewer.is_alive():raise KeyboardInterrupt
        for _ in range(5 if args.viewer else 1):scene.step()
        readings=bank.read(diagnostics=True)
        for name,r in readings.items():
            ds=np.full(256,np.inf);normals=np.zeros((256,3))
            for entity in [target,blocker]:
                centre,R=poses[id(entity)]
                d,n=box_hits(r['origin_world_m'],r['directions_world'],centre,R,size)
                closer=d<ds;ds[closer]=d[closer];normals[closer]=n[closer]
            cosines=np.einsum('ij,ij->i',normals,-r['directions_world'])
            expected=model.response(ds,cosines)
            assert r['status']==expected['status'],(phase,value,name,r['status'],expected['status'])
            if expected['relative_signal'] is not None:
                error=abs(r['relative_signal']-expected['relative_signal']);errors.append(error)
                np.testing.assert_allclose(r['relative_signal'],expected['relative_signal'],atol=8e-5,rtol=0,
                    err_msg=f'{phase}, {value}, {name}')
            target_mask=np.isin(r['hit_geom_ids'],list(target_ids))
            blocker_mask=np.isin(r['hit_geom_ids'],list(blocker_ids))
            records.append(dict(phase=phase,coordinate=coordinate,value=float(value),sensor=name,
                relative_signal=r['relative_signal'],status=r['status'],
                target_signal=float(r['contributions'][target_mask].sum()),
                blocker_signal=float(r['contributions'][blocker_mask].sum()),
                target_hit_rays=int(target_mask.sum()),blocker_hit_rays=int(blocker_mask.sum()),
                contributing_rays=r['contributing_rays'],expected_signal=expected['relative_signal']))
        snapshots.append(dict(phase=phase,coordinate=coordinate,value=float(value),signals={n:readings[n]['relative_signal'] for n in names}))
        return readings

    set_box(target,(1,0,.06));set_box(blocker,(2,0,.06))
    empty=measure('empty','case',0)
    assert all(r['relative_signal']==0 for r in empty.values())
    print('1/3: moving a 4 x 4 x 20 mm box toward and away from P6...',flush=True)
    distances=np.unique(np.r_[np.linspace(.25,20,40),[.05,.159,1.,2.3841059603,5.,8.26,12.,15.523178807947021,25.]])
    for d in distances:
        set_box(target,origin+R6[:,0]*(d/1000+size[0]/2))
        measure('range','front_face_gap_mm',d)
    range_rows=[r for r in records if r['phase']=='range' and r['sensor']=='P6']
    assert next(r for r in range_rows if r['value']==.05)['status']=='too_close_unsupported'
    assert all(r['relative_signal']==0 for r in range_rows if r['value']>=20)
    assert next(r for r in range_rows if r['value']==8.26)['relative_signal']>0

    print('2/3: moving the box across the P6-P7 sector...',flush=True)
    # Fixed radius around the robot axle; box front face points toward the axle.
    radius=.044
    for angle in np.linspace(0,45,91):
        yaw=math.radians(angle)
        set_box(target,(radius*math.cos(yaw),radius*math.sin(yaw),origin[2]),yaw)
        measure('sector','bearing_deg',angle)

    print('3/3: moving a reflecting foreground box across a rear box...',flush=True)
    set_box(target,origin+R6[:,0]*(.012+size[0]/2));set_box(blocker,(2,0,.06))
    rear_only=measure('rear_only','case',0)['P6']['relative_signal']
    for lateral in np.linspace(-7,7,29):
        set_box(blocker,origin+R6[:,0]*(.005+size[0]/2)+R6[:,1]*lateral/1000)
        measure('occlusion','blocker_lateral_mm',lateral)
    centre=next(r for r in records if r['phase']=='occlusion' and r['sensor']=='P6' and r['value']==0)
    assert centre['blocker_hit_rays']>0 and centre['target_hit_rays']==0,centre
    both_signal=centre['relative_signal']
    set_box(target,(1,0,.06));set_box(blocker,origin+R6[:,0]*(.005+size[0]/2))
    near_only=measure('near_only','case',0)['P6']['relative_signal']
    np.testing.assert_allclose(both_signal,near_only,atol=1e-8,rtol=0)

    sector={n:[r for r in records if r['phase']=='sector' and r['sensor']==n] for n in ['P6','P7']}
    gaps=[a['value'] for a,b in zip(sector['P6'],sector['P7']) if a['relative_signal']==0 and b['relative_signal']==0]
    overlap=[a['value'] for a,b in zip(sector['P6'],sector['P7']) if a['relative_signal']>0 and b['relative_signal']>0]
    out.mkdir(parents=True,exist_ok=True)
    with (out/'readings.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
    report=dict(model_id=model.config['model_id'],genesis_version=gs.__version__,passed=True,
        box_size_mm=(size*1000).tolist(),sensor_count=8,poses=len(snapshots),sensor_readings=len(records),
        max_signal_error_vs_independent_box_intersections=max(errors),
        sector_radius_mm=radius*1000,gap_sample_bearings_deg=gaps,overlap_sample_bearings_deg=overlap,
        occlusion=dict(rear_only_signal=rear_only,front_only_signal=near_only,both_aligned_signal=both_signal,
            aligned_rear_hit_rays=centre['target_hit_rays'],aligned_front_hit_rays=centre['blocker_hit_rays']),
        checks_passed=['all-eight readings agree with independent box intersections','empty scene zero',
            'close status explicit','beyond-range zero','fully hidden rear box has no first-hit contributions',
            'fully aligned two-box output equals foreground-only output'],
        scope='fixed robot, teleported fixed boxes; actual Genesis colliders with CPU optical queries, no navigation or physical validation')
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    fig,axes=plt.subplots(3,1,figsize=(10,10),layout='constrained')
    axes[0].plot([r['value'] for r in range_rows],[np.nan if r['relative_signal'] is None else r['relative_signal'] for r in range_rows],color='#2563eb',marker='.',label='P6: finite box')
    axes[0].axvline(model.knots[-1],color='#94a3b8',ls=':',label='Maximum ray-path range')
    axes[0].set(xlabel='Gap from P6 origin to box front face (mm)',ylabel='Relative signal',title='Small-box test in Genesis: approach / retreat')
    axes[0].legend(frameon=False,fontsize=9)
    for n,color in [('P6','#2563eb'),('P7','#dc2626')]:
        rows=sector[n];axes[1].plot([r['value'] for r in rows],[r['relative_signal'] for r in rows],label=n,color=color)
    axes[1].set(xlabel='Box bearing around robot axle (degrees)',ylabel='Relative signal',title='Box crossing from front P6 toward front-left P7; radius = 44 mm')
    axes[1].legend(frameon=False)
    occ=[r for r in records if r['phase']=='occlusion' and r['sensor']=='P6']
    axes[2].plot([r['value'] for r in occ],[r['relative_signal'] for r in occ],color='#334155',label='Total P6 signal')
    axes[2].plot([r['value'] for r in occ],[r['target_signal'] for r in occ],color='#2563eb',label='Rear box contribution')
    axes[2].plot([r['value'] for r in occ],[r['blocker_signal'] for r in occ],color='#ea580c',label='Foreground box contribution')
    axes[2].set(xlabel='Foreground box sideways offset (mm)',ylabel='Relative signal',title='Reflecting foreground box hides the rear box')
    axes[2].legend(frameon=False,fontsize=9)
    for ax in axes:ax.grid(alpha=.2)
    fig.supxlabel('Frozen model, N=256 per sensor • no weight renormalization • own-robot optical geometry excluded',fontsize=10)
    for ext in ['png','svg']:fig.savefig(out/('comparison.'+ext),dpi=170)
    print(json.dumps(report,indent=2),flush=True)
    if args.viewer:
        set_box(target,origin+R6[:,0]*(.00826+size[0]/2));set_box(blocker,(2,0,.06));scene.step()
        r=bank.read(diagnostics=True)['P6']
        for j in range(0,256,8):
            length=min(r['distances_m'][j],model.knots[-1]/1000)
            scene.draw_debug_arrow(pos=origin,vec=r['directions_world'][j]*length,radius=.00007,color=(1.,.5,0.,1.))
        print('Final scene: box 8.26 mm before P6. Close viewer or press Ctrl+C.',flush=True)
        while scene.viewer.is_alive():scene.step()


if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('\nBox demonstration stopped.',flush=True)
