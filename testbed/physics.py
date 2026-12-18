"""Shared HeRo physics settings, pose helpers and single-robot scene."""
import math
from pathlib import Path

from .differential_drive import DDRController

ROOT = Path(__file__).resolve().parents[1]


def pose(robot):
    position = robot.get_pos().detach().cpu().numpy().reshape(3)
    qw, qx, qy, qz = robot.get_quat().detach().cpu().numpy().reshape(4)
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy*qy + qz*qz))
    values = [float(x) for x in position] + [yaw]
    if not all(math.isfinite(x) for x in values):
        raise RuntimeError("Robot pose became non-finite.")
    return values


def ideal_pose(start, v, w, time):
    x, y, _, yaw = start
    if abs(w) < 1e-10:
        return x + v*time*math.cos(yaw), y + v*time*math.sin(yaw), yaw + w*time
    return (x + v/w*(math.sin(yaw+w*time)-math.sin(yaw)),
            y - v/w*(math.cos(yaw+w*time)-math.cos(yaw)), yaw+w*time)


def physics_profile_settings(config, profile="study"):
    """Explicit configured values; official profile ports upstream 6b4363a."""
    if profile not in ("study", "official"):
        raise ValueError(f"Unknown physics profile: {profile}")
    official = profile == "official"
    rigid = dict(enable_self_collision=False)
    if official:
        rigid.update(enable_collision=True, enable_joint_limit=True, disable_constraint=False,
                     max_collision_pairs=2000, iterations=50, ls_iterations=50)
    return dict(profile=profile, dt_s=0.01, gravity_m_s2=[0, 0, -9.81],
                substeps=10 if official else 4,
                wheel_friction=1.0 if official else 0.8,
                floor_friction=None if official else 0.02,
                base_and_fixed_caster_friction=0.06 if official else 0.02,
                velocity_gain=6.0 if official else 0.01, position_gain=0.0,
                torque_limit_Nm=0.04 if official else config["dynamics_assumptions"]["wheel_joint_effort_limit_Nm"],
                default_armature=0.001 if official else 0.0,
                rigid_options=rigid)


def build_scene(config, headless=False, retain_sensor_links=False, obstacles=(), physics_profile="study"):
    """Build the same provisional driving physics for demos and sweeps."""
    radius = config["wheel_geometry"]["rolling_radius_m"]
    separation = config["wheel_geometry"]["centre_separation_m"]
    import genesis as gs

    settings = physics_profile_settings(config, physics_profile)
    dt = settings["dt_s"]
    gs.init(backend=gs.cpu, logging_level="warning")
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(dt=dt, substeps=settings["substeps"], gravity=settings["gravity_m_s2"]),
        rigid_options=gs.options.RigidOptions(**settings["rigid_options"]),
        viewer_options=gs.options.ViewerOptions(
            camera_pos=(0.45, -0.55, 0.40), camera_lookat=(0.08, 0, 0.03),
            camera_fov=45, refresh_rate=60),
        show_viewer=not headless,
    )
    floor = scene.add_entity(gs.morphs.Plane(), material=gs.materials.Rigid(friction=settings["floor_friction"]))
    spawn = list(config["frames"]["nominal_spawn_base_link_xyz_m"])
    spawn[2] += 0.001  # Settle the wheels onto the floor before measuring motion.
    retained = [s["frame"] for s in config["sensors"]] if retain_sensor_links else []
    robot = scene.add_entity(
        gs.morphs.URDF(file=str(ROOT / "hero-model" / "hero.urdf"),
                       pos=tuple(spawn), fixed=False, merge_fixed_links=True, default_armature=settings["default_armature"],
                       links_to_keep=retained),
        material=gs.materials.Rigid(friction=settings["wheel_friction"]),
    )
    for obstacle in obstacles:
        scene.add_entity(
            gs.morphs.Box(size=obstacle["size"], pos=obstacle["pos"], fixed=True),
            material=gs.materials.Rigid(friction=0.8),
            surface=gs.surfaces.Default(color=obstacle.get("color", (0.25, 0.6, 0.85))),
        )
    scene.build()
    controller = DDRController(robot, radius, separation)
    # Study supports remain the original low-friction fixed caster proxies.
    # The official profile sets every non-wheel link to 0.06, as upstream does.
    if physics_profile == "official":
        for link in robot.links:
            link.set_friction(settings["wheel_friction"] if "wheel" in link.name
                              else settings["base_and_fixed_caster_friction"])
    else:
        robot.get_link("base_link").set_friction(settings["base_and_fixed_caster_friction"])
    settings["effective_floor_friction"] = float(floor.geoms[0].get_friction().item())
    controller.physics_settings = settings
    robot.set_dofs_kp([0.0, 0.0], dofs_idx_local=controller.wheel_dofs)
    robot.set_dofs_kv([settings["velocity_gain"]]*2, dofs_idx_local=controller.wheel_dofs)
    torque = settings["torque_limit_Nm"]
    robot.set_dofs_force_range([-torque, -torque], [torque, torque],
                              dofs_idx_local=controller.wheel_dofs)
    return scene, robot, controller, dt
