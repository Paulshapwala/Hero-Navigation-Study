"""Inspect the provisional HeRo URDF in Genesis; no drive or IR model yet."""
import argparse
import json
from pathlib import Path

import genesis as gs
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--steps', type=int, default=None)
    args = parser.parse_args()
    if args.steps is not None and args.steps < 1:
        parser.error('--steps must be positive')
    model_dir = Path(__file__).resolve().parents[1] / 'hero-model'
    config = json.loads((model_dir / 'sensors.json').read_text())
    spawn = config['frames']['nominal_spawn_base_link_xyz_m']
    sensor_names = ['sensor_' + name for name in
                    ('p6', 'p7', 'p5', 'p3', 'p0', 'p1', 'p2', 'p4')]
    gs.init(backend=gs.cpu)
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(dt=0.01, gravity=(0, 0, 0)),
        rigid_options=gs.options.RigidOptions(enable_self_collision=False),
        viewer_options=gs.options.ViewerOptions(
            camera_pos=(0.23, -0.23, 0.18),
            camera_lookat=(0, 0, 0.04), camera_fov=40, refresh_rate=60),
        show_viewer=not args.headless,
    )
    scene.add_entity(gs.morphs.Plane())
    robot = scene.add_entity(gs.morphs.URDF(
        file=str(model_dir / 'hero.urdf'), pos=tuple(spawn),
        fixed=True, merge_fixed_links=True, links_to_keep=sensor_names,
    ))
    scene.build()
    print('\nHeRo loaded: fixed base, zero gravity; geometry inspection only.', flush=True)
    for name in sensor_names:
        link = robot.get_link(name)
        pos = link.get_pos().detach().cpu().numpy().reshape(3)
        quat = link.get_quat().detach().cpu().numpy().reshape(4)
        w, x, y, z = quat
        direction = np.array([1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)])
        if not np.isfinite(pos).all() or not np.isfinite(direction).all():
            raise ValueError(f'Invalid frame: {name}')
        expected = next(s for s in config['sensors'] if s['frame'] == name)
        np.testing.assert_allclose(pos, np.array(spawn) + expected['xyz_m'], atol=1e-6)
        np.testing.assert_allclose(direction, expected['direction_unit_vector'], atol=1e-6)
        print(f'{name}: world metres={pos.round(6)}, direction={direction.round(4)}', flush=True)
        if not args.headless:
            scene.draw_debug_arrow(pos=pos, vec=direction * 0.04,
                                   radius=0.0005, color=(1.0, 0.5, 0.0, 1.0))
    limit = args.steps if args.steps is not None else (5 if args.headless else None)
    step = 0
    try:
        while limit is None or step < limit:
            if not args.headless and not scene.viewer.is_alive():
                break
            scene.step()
            step += 1
    except KeyboardInterrupt:
        pass
    print(f'Completed {step} simulation steps.', flush=True)


if __name__ == '__main__':
    main()
