# HeRo provisional URDF model

This package is a geometry and dynamics starting point exported directly from the saved FreeCAD assembly. **Mounting, tyre and mass values are provisional.** It does not establish the real robot's missing physical measurements.

## Contents

```
hero-model/
├── hero.urdf
├── meshes/
│   ├── body.obj
│   ├── body.mtl
│   ├── wheel.obj
│   ├── wheel.mtl
│   ├── sensor_housing.obj
│   └── sensor_housing.mtl
├── sensors.json
├── validation.json
└── README.md
```

Material files retain component colour assignments; rendering support depends on the importing simulator. The mesh paths in the URDF are relative to `hero.urdf`; keep the folder together and load the URDF by its full path. OBJ vertices are already in **metres**, with mesh scale `1 1 1`. A ROS consumer that requires resource URIs can adapt the three relative references to its installed `package://` paths; this folder is a portable model bundle, not an installed ROS package.

## Frames and articulation

- `base_link` is the axle midpoint: +X forward candidate, +Y left, +Z up. The chosen forward sign still needs physical PCB-to-chassis verification.
- Spawn the base at **z = 0.025 m** to put the provisional tyres and caster balls on z=0. The current rolling radius is 0.025 m.
- `left_wheel_link` and `right_wheel_link` have continuous joints at y = +0.0323 m and -0.0323 m. Both joint axes are +Y. Positive equal joint velocities roll the robot forward.
- Eight fixed links, `sensor_p6`, `sensor_p7`, `sensor_p5`, `sensor_p3`, `sensor_p0`, `sensor_p1`, `sensor_p2`, `sensor_p4`, sit at the assumed optical-face midpoints. **Local +X is the sensing direction.** These are range-sensor frames, not camera optical frames with +Z forward.

Each sensor link contains its housing visual and collision. Housing geometry extends inward from the optical origin, so the sensor origin and housing centre are intentionally different.

## Visual and collision geometry

`body.obj` bakes the current global placement of the six original body meshes, the PCB and caster proxies into axle-centred coordinates. It includes the e-hat even though that part was hidden in the CAD editing view. Decorative CAD arrows, origin markers, floor plane and sensing rays are omitted.

`wheel.obj` combines the printed wheel and provisional annular tyre, centred on the axle with its mesh-local axis along Z. Each wheel visual has the rotation needed to reproduce the FreeCAD placement. Both wheel links remain aligned with the robot frame at zero joint angle.

`sensor_housing.obj` contains one local housing and cosmetic lens windows, reused at the eight exported fixed optical poses. It is not a detailed manufacturer sensor solid.

Collision geometry uses:

- A conservative main-shell cylinder, a USB-cover box and a thin PCB cylinder. The main-shell cylinder fills concavities and wheel recesses.
- Two coaxial cylinders per wheel: the tyre and the printed wheel/hub extent.
- One oriented box per sensor housing. Cosmetic windows projecting 0.12 mm beyond the housing are omitted from collision.
- Caster spheres and support cylinders attached to the body. Casters are simplified sliding support contacts, not articulated ball mechanisms.

Default adjacent body/wheel self-collision should remain disabled. An engine that enables self-collision needs appropriate body-wheel pair filtering or a more detailed shell collision model.

## Preserved assumptions

`sensors.json` preserves every shared CAD parameter and each sensor's anchor, optical offsets, yaw trim and upward tilt, with explicit original units. It includes the PCB transform, sensor poses and direction vectors in SI units, source-file checksum, collision definitions and pending measured values.

Starting values include a 50 mm tyre diameter, 8 mm tyre width, 64.6 mm wheel track, 57.6 mm PCB underside height above floor, 1.6 mm board thickness and 8 mm radial optical offsets. These are assumptions; known footprint origins and original printed-part geometry are distinguished from them.

URDF inertial elements use explicit estimates: 0.100 kg for the static body, 0.020 kg per wheel and 0.00023 kg per sensor. Total estimated mass is 0.14184 kg. Body and sensor inertias use box approximations; wheel inertia uses a solid cylinder. These values are suitable starting inputs for a physics engine, not measured mass properties.

## Scope and updates

The package provides geometry, articulation and sensor frames. It does **not** add a simulator-specific drive controller, IR ray plugin, noise model, field of view or calibrated sensor response. Configure contact friction and motor controllers in the consuming simulator. Low caster/body contact friction and higher tyre friction are appropriate starting assumptions for a drive check.

This plain URDF is a snapshot, not a live connection to FreeCAD. After changing dimensions in FreeCAD, save the assembly, rerun `export_hero_cad.py` using FreeCAD's command-line Python runtime, then run `build_hero_urdf.py` and `validate_hero_model.py` from the companion workspace. Those export/validation scripts are retained beside this package in the workspace's `output` folder. Editing `sensors.json` alone does not move the meshes or joints.

Static validation checks the connected link tree, all mesh/material references, metre units, positive collision dimensions and inertias, both wheel placements, and all eight sensor positions and +X directions against the CAD export. Physical accuracy and full real-world envelope remain pending.

A PyBullet smoke test also loaded all ten joints, verified the eight optical frames, settled the robot on a floor, and drove it approximately 0.10 m with equal wheel speeds. This is a basic import/motion check with assumed dynamics, not physical calibration.
