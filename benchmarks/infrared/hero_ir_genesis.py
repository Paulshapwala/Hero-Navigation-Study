"""Run or validate the frozen eight-sensor HeRo model in a Genesis scene."""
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


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--project-dir',type=Path,default=Path(__file__).resolve().parents[2])
    p.add_argument('--headless',action='store_true')
    p.add_argument('--validate',action='store_true')
    p.add_argument('--steps',type=int,default=100)
    p.add_argument('--wall-distance-mm',type=float,default=8.26)
    p.add_argument('--wall-tilt-deg',type=float,default=0.)
    p.add_argument('--report',type=Path)
    args=p.parse_args()
    if args.steps<1 or not np.isfinite(args.wall_distance_mm) or args.wall_distance_mm<=0:p.error('Positive steps and wall distance required')
    if not np.isfinite(args.wall_tilt_deg) or abs(args.wall_tilt_deg)>=85:p.error('Wall tilt must be finite and less than 85 degrees')
    sys.path.insert(0,str(args.project_dir/'sensor model'))
    from genesis_ir import GenesisIRBank,InitialIRModel,as_numpy,rotation_from_quat
    model=InitialIRModel()
    cfg=json.loads((args.project_dir/'hero-model/sensors.json').read_text())
    gs.init(backend=gs.cpu,logging_level='warning')
    scene=gs.Scene(sim_options=gs.options.SimOptions(dt=.01,gravity=(0,0,0)),
        rigid_options=gs.options.RigidOptions(enable_self_collision=False),show_viewer=not args.headless,
        viewer_options=gs.options.ViewerOptions(camera_pos=(.15,-.18,.15),camera_lookat=(.03,0,.058),camera_fov=40))
    scene.add_entity(gs.morphs.Plane())
    robot=scene.add_entity(gs.morphs.URDF(file=str(args.project_dir/'hero-model/hero.urdf'),
        pos=cfg['frames']['nominal_spawn_base_link_xyz_m'],fixed=True,merge_fixed_links=True,
        links_to_keep=[s['frame'] for s in cfg['sensors']]))
    size=(.002,.12,.10)
    wall=scene.add_entity(gs.morphs.Box(size=size,pos=(1,0,0),fixed=True),surface=gs.surfaces.Default(color=(.25,.6,.85)))
    blocker=scene.add_entity(gs.morphs.Box(size=(.001,.003,.025),pos=(2,0,0),fixed=True),surface=gs.surfaces.Default(color=(.9,.4,.15)))
    scene.build()
    bank=GenesisIRBank(scene,robot,cfg,model)
    cases=[]

    def pose_wall(reference,d_mm,tilt_deg=0.):
        link=robot.get_link(next(s['frame'] for s in cfg['sensors'] if s['reference']==reference))
        origin=as_numpy(link.get_pos()).reshape(3)
        R=rotation_from_quat(as_numpy(link.get_quat()))
        yaw=math.atan2(R[1,0],R[0,0])+math.radians(tilt_deg)
        normal=np.array([math.cos(yaw),math.sin(yaw),0.])
        wall.set_pos(origin+R[:,0]*d_mm/1000+normal*size[0]/2)
        wall.set_quat((math.cos(yaw/2),0,0,math.sin(yaw/2)))
        scene.step()
        return origin,R

    def analytic(d_mm,tilt_deg,half=False):
        a=math.radians(tilt_deg);m=np.array([math.cos(a),math.sin(a),0.])
        den=model.directions@m
        distances=np.full(256,np.inf)
        valid=den>1e-12
        distances[valid]=d_mm*math.cos(a)/den[valid]/1000
        if half:distances[distances*model.directions[:,2]<1e-6]=np.inf
        return model.response(distances,den),distances,den

    if args.validate:
        scene.step()
        empty=bank.read()
        assert all(v['relative_signal']==0 and v['status']=='no_detection' for v in empty.values()),empty
        cases.append(dict(case='empty_scene_all_eight',passed=True))
        # Validate all sensor poses, not only P6. Distances and normals come from live colliders.
        for reference,_ in bank.sensors:
            pose_wall(reference,8.26)
            actual=bank.read(diagnostics=True)[reference]
            expected,dist,den=analytic(8.26,0)
            np.testing.assert_allclose(actual['distances_m'],dist,atol=3e-7,rtol=0)
            np.testing.assert_allclose(actual['incidence_cosines'],den,atol=3e-5,rtol=0)
            np.testing.assert_allclose(actual['relative_signal'],expected['relative_signal'],atol=3e-5,rtol=0)
            cases.append(dict(case='facing_wall_'+reference,signal=actual['relative_signal'],expected=expected['relative_signal'],passed=True))
        for d in [1.,2.3841059602649004,5.,8.26,12.,14.]:
            for tilt in [0.,30.,60.]:
                pose_wall('P6',d,tilt)
                actual=bank.read()['P6'];expected,_,_=analytic(d,tilt)
                np.testing.assert_allclose(actual['relative_signal'],expected['relative_signal'],atol=6e-5,rtol=0)
                cases.append(dict(case='P6_wall_sweep',distance_mm=d,tilt_deg=tilt,signal=actual['relative_signal'],expected=expected['relative_signal'],passed=True))
        # Shift the half-wall edge 1 um above sensor height to avoid a ray exactly on an edge.
        origin,R=pose_wall('P6',8.26)
        pos=as_numpy(wall.get_pos()).reshape(3);pos[2]=origin[2]+size[2]/2+1e-6;wall.set_pos(pos);scene.step()
        actual=bank.read()['P6'];expected,_,_=analytic(8.26,0,half=True)
        np.testing.assert_allclose(actual['relative_signal'],expected['relative_signal'],atol=6e-5,rtol=0)
        cases.append(dict(case='half_wall',signal=actual['relative_signal'],expected=expected['relative_signal'],passed=True))
        pose_wall('P6',25.)
        actual=bank.read()['P6'];assert actual['relative_signal']==0 and actual['status']=='no_detection'
        cases.append(dict(case='beyond_range',passed=True))
        pose_wall('P6',.05)
        actual=bank.read()['P6'];assert actual['relative_signal'] is None and actual['status']=='too_close_unsupported',actual
        cases.append(dict(case='too_close_unsupported',passed=True))
        origin,R=pose_wall('P6',8.26)
        blocker.set_pos(origin+R[:,0]*.004+R[:,0]*.0005)
        scene.step()
        actual=bank.read(diagnostics=True)['P6']
        blocker_ids={g.idx for g in blocker.geoms}
        blocked=np.isin(actual['hit_geom_ids'],list(blocker_ids))
        assert blocked.any() and (~blocked).any()
        assert np.all(actual['distances_m'][blocked]<.006)
        cases.append(dict(case='foreground_reflecting_blocker',blocker_rays=int(blocked.sum()),wall_rays=int((~blocked).sum()),signal=actual['relative_signal'],passed=True))
        # Transform the complete scene: sensor origins and ray axes must follow the robot.
        blocker.set_pos((2,0,0));wall.set_pos((1,0,0))
        yaw=math.radians(37)
        robot.set_pos((.05,-.03,.025));robot.set_quat((math.cos(yaw/2),0,0,math.sin(yaw/2)));scene.step()
        pose_wall('P7',8.26,30)
        actual=bank.read()['P7'];expected,_,_=analytic(8.26,30)
        np.testing.assert_allclose(actual['relative_signal'],expected['relative_signal'],atol=6e-5,rtol=0)
        cases.append(dict(case='translated_rotated_robot_P7',signal=actual['relative_signal'],expected=expected['relative_signal'],passed=True))
        print(f'Passed {len(cases)} Genesis integration checks.',flush=True)
    else:
        pose_wall('P6',args.wall_distance_mm,args.wall_tilt_deg)

    readings=bank.read(diagnostics=not args.headless)
    if not args.headless:
        for reference,result in readings.items():
            origin=result['origin_world_m']
            for j in range(0,256,16):
                d=result['distances_m'][j]
                length=min(d,model.knots[-1]/1000)
                scene.draw_debug_arrow(pos=origin,vec=result['directions_world'][j]*length,radius=.00008,
                    color=(1.,.45,.05,1.) if np.isfinite(d) and d<=model.knots[-1]/1000 else (.4,.4,.4,1.))
        print('Sparse debug rays drawn for all sensors; close the viewer to finish.',flush=True)
    previous_summary=None
    try:
        for step in range(args.steps if args.headless else 1000000000):
            if not args.headless and not scene.viewer.is_alive():break
            if args.validate and args.headless:break
            scene.step()
            readings=bank.read()
            summary={name:(r['status'],None if r['relative_signal'] is None else round(r['relative_signal'],6))
                     for name,r in readings.items()}
            if summary!=previous_summary:
                print(summary,flush=True)
                previous_summary=summary
    except KeyboardInterrupt:
        print('\nSimulation stopped.',flush=True)
    report=dict(model_id=model.config['model_id'],genesis_version=gs.__version__,passed=True,
        cases=cases,n_sensors=8,rays_per_sensor=256,ray_backend='CPU trimesh ray queries over live Genesis collision triangles',
        optical_self_exclusion='own robot only; physics collision geometry remains enabled',
        sampling='on demand after scene steps; demo dt=0.01s, no firmware timing scheduler',
        limitation='single unbatched rigid scene; fixed robot bench, no driving/controller or physical validation')
    if args.report:
        args.report.parent.mkdir(parents=True,exist_ok=True);args.report.write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':main()
