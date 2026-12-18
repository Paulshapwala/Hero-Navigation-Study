"""Build a shared, settled Genesis arena for a policy or an interactive demo."""
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
import trimesh
from matplotlib.path import Path as Polygon

from .differential_drive import DDRController
from .physics import ROOT, physics_profile_settings
from .sensors import SensorSpec

models = ROOT / "arenas"


def layout(index):
    mesh = trimesh.load(models / f"arena_{index}/arena.obj", force="mesh", skip_materials=True)
    # Gazebo's URDF applies +90 degrees about Z. Sample wall tops at 10 mm.
    axis = (np.arange(400) - 199.5) / 100
    points = np.stack(np.meshgrid(axis, axis), axis=-1).reshape(-1, 2)
    mask = np.zeros(len(points), bool)
    for tri in mesh.triangles:
        if tri[:, 2].min() > .29:
            mask |= Polygon(tri[:, [1, 0]] * [-1, 1]).contains_points(points, radius=1e-9)
    mask = mask.reshape(400, 400)
    # Merge equal runs in consecutive rows into solid rectangular colliders.
    active, boxes = {}, []
    for j, row in enumerate(np.vstack((mask, np.zeros(400, bool)))):
        runs = set(map(tuple, np.flatnonzero(np.diff(np.r_[False, row, False])).reshape(-1, 2)))
        for a,b in sorted(active.keys() - runs):
            start = active.pop((a,b))
            boxes.append(((a+b)/200-2, (start+j)/200-2, (b-a)/100, (j-start)/100))
        for run in runs:
            active.setdefault(run, j)
    return np.asarray(boxes, dtype=float)


def spawn_points(boxes, count):
    # Reserve a clear forward lane for each robot with 10 cm side clearance.
    starts = []
    for y in [-.22,.22,-.68,.68,-1.14,1.14,-1.6,1.6]:
        for x in [-.42,-1.48,.64]:
            gaps = np.abs(boxes[:,:2] - [x+.25,y]) - boxes[:,2:]/2 - [.35,.10]
            if np.all(gaps.max(axis=1)>0):
                starts.append((x,y))
                break
        if len(starts)==count:
            return starts
    # Additional parallel lanes for layouts with central obstacles.
    for y in np.arange(-1.7, 1.71, .25):
        for x in np.arange(-1.65, 1.31, .25):
            if any(abs(y-b)<.21 and abs(x-a)<.71 for a,b in starts):
                continue
            gaps = np.abs(boxes[:,:2] - [x+.25,y]) - boxes[:,2:]/2 - [.35,.10]
            if np.all(gaps.max(axis=1)>0):
                starts.append((round(float(x), 3),round(float(y), 3)))
            if len(starts)==count:
                return starts
    raise ValueError("Insufficient clear lanes for this group.")


@dataclass
class Arena:
    scene: object
    robots: list
    controls: list
    banks: list
    dt: float
    camera: object | None


def build_arena(arena=3, robots_count=2, *, headless=True, plain=False, snapshot=False,
                sensor="legacy", range_mm=None):
    """Initialize Genesis once per process. Lists use matching zero-based robot indices."""
    if arena not in range(8) or robots_count not in range(1, 9):
        raise ValueError("Expected arena 0–7 and 1–8 robots")
    spec = SensorSpec(sensor, range_mm)
    boxes = layout(arena)
    starts = spawn_points(boxes, robots_count)
    camera = None
    import genesis as gs
    config = json.loads((ROOT/'hero-model/sensors.json').read_text())
    s = physics_profile_settings(config)
    gs.init(backend=gs.cpu, logging_level="warning")
    scene = gs.Scene(sim_options=gs.options.SimOptions(dt=s['dt_s'],substeps=s['substeps']),
        rigid_options=gs.options.RigidOptions(**s['rigid_options']),
        vis_options=gs.options.VisOptions(ambient_light=(.32,.32,.32) if not plain else (.1,.1,.1)),
        viewer_options=gs.options.ViewerOptions(camera_pos=(0,-2.6,5.7),camera_lookat=(0,0,.02),camera_fov=46),
        show_viewer=not headless)
    scene.add_entity(gs.morphs.Plane(visualization=plain),material=gs.materials.Rigid(friction=s['floor_friction']))
    for x,y,w,h in boxes:
        scene.add_entity(gs.morphs.Box(size=(w,h,.27),pos=(x,y,.135),fixed=True,visualization=plain),
                         surface=gs.surfaces.Default(color=(.14,.32,.43)))
    if not plain:
        # Only the original plane and boxes participate in contact and IR queries.
        visual = models / "textures" / f"arena_{arena}.obj"
        scene.add_entity(gs.morphs.Mesh(file=str(visual), fixed=True, collision=False))
    robots = []
    for x,y in starts:
        robots.append(scene.add_entity(gs.morphs.URDF(file=str(ROOT/'hero-model/hero.urdf'),
            pos=(x,y,config['frames']['nominal_spawn_base_link_xyz_m'][2]+.001),
            fixed=False,merge_fixed_links=True,links_to_keep=[v['frame'] for v in config['sensors']],
            default_armature=s['default_armature']),material=gs.materials.Rigid(friction=s['wheel_friction'])))
    if snapshot:
        camera = scene.add_camera(res=(1200, 1200), pos=(0,-2.6,5.7),
                                  lookat=(0,0,.02), fov=46, GUI=False)
    scene.build()
    controls = []
    for robot in robots:
        robot.get_link('base_link').set_friction(s['base_and_fixed_caster_friction'])
        g = config['wheel_geometry']
        c = DDRController(robot,g['rolling_radius_m'],g['centre_separation_m'])
        ids = c.wheel_dofs
        robot.set_dofs_kp([0.,0.],dofs_idx_local=ids)
        robot.set_dofs_kv([s['velocity_gain']]*2,dofs_idx_local=ids)
        t = s['torque_limit_Nm']
        robot.set_dofs_force_range([-t]*2,[t]*2,dofs_idx_local=ids)
        controls.append(c)
    banks = spec.attach(scene, robots, config, boxes)
    for _ in range(30):
        scene.step()
    return Arena(scene, robots, controls, banks, s["dt_s"], camera)
