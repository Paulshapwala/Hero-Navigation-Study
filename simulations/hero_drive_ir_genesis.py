"""Drive a free HeRo while reading its eight frozen 256-ray IR sensors."""

import argparse
import csv
from datetime import datetime
from importlib.metadata import version
import json
import math
from pathlib import Path
import sys

from hero_drive_genesis import ROOT, build_scene, pose, wheel_speeds

sys.path.insert(0, str(ROOT / "sensor model"))
from genesis_ir import GenesisIRBank


def write_csv(path, rows, columns):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def plot_run(output, motion, sensors, references, wall_x):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 1, figsize=(10, 8), layout="constrained")
    axes[0].plot([r["x_m"] for r in motion], [r["y_m"] for r in motion], label="Robot axle midpoint")
    if wall_x is not None:
        axes[0].plot([wall_x, wall_x], [-0.1, 0.1], linewidth=4, label="Wall front face")
    axes[0].set(xlabel="x (m)", ylabel="y (m)", title="Actual trajectory")
    axes[0].set_aspect("equal", adjustable="datalim")
    axes[0].legend()
    for reference in references:
        rows = [r for r in sensors if r["sensor"] == reference]
        axes[1].plot([r["time_s"] for r in rows],
                     [r["relative_signal"] if r["relative_signal"] is not None else float("nan") for r in rows],
                     label=reference)
    axes[1].set(xlabel="Simulation time after settling (s)", ylabel="Relative IR signal",
                title="Eight sensor outputs (undefined too-close readings are gaps)")
    axes[1].legend(ncol=4)
    for ax in axes:
        ax.grid(alpha=0.25)
    fig.savefig(output / "drive-and-sensors.png", dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v", type=float, default=0.05, help="Forward command (m/s)")
    parser.add_argument("--w", "--omega", dest="w", type=float, default=0.0, help="Yaw-rate command (rad/s)")
    parser.add_argument("--duration", type=float, default=5.0, help="Command duration in simulation seconds")
    parser.add_argument("--wall-x", type=float, default=0.20, help="Wall front-face world x (m)")
    parser.add_argument("--empty", action="store_true", help="Omit the wall")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--show-rays", action="store_true", help="Draw a moving subset of rays at 10 Hz")
    parser.add_argument("--plot", action="store_true", help="Also save trajectory and sensor plots")
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    if not all(math.isfinite(x) for x in (args.v, args.w, args.duration, args.wall_x)):
        parser.error("Commands, duration and wall position must be finite")
    if args.duration <= 0 or (not args.empty and args.wall_x < 0.04):
        parser.error("Duration must be positive; wall front must be at least 0.04 m from the initial axle")
    if args.plot:
        import matplotlib  # Check availability before starting a long run.
    config = json.loads((ROOT / "hero-model/sensors.json").read_text())
    targets = wheel_speeds(args.v, args.w, config["wheel_geometry"]["rolling_radius_m"],
                          config["wheel_geometry"]["centre_separation_m"])
    limit = config["dynamics_assumptions"]["wheel_joint_velocity_limit_rad_s"]
    if max(abs(x) for x in targets) > limit:
        parser.error(f"Command exceeds the configured {limit:g} rad/s wheel limit")
    obstacles = [] if args.empty else [dict(size=(0.01, 0.20, 0.10), pos=(args.wall_x+0.005, 0, 0.05))]
    scene, robot, controller, dt = build_scene(config, args.headless, retain_sensor_links=True, obstacles=obstacles)
    bank = GenesisIRBank(scene, robot, config)
    references = [name for name, _ in bank.sensors]
    controller.stop()
    for _ in range(50):
        scene.step()
    start = pose(robot)
    previous_yaw, unwrapped_yaw = start[3], start[3]
    sensor_rows, motion_rows = [], []
    interrupted = False

    def record(time, current):
        readings = bank.read(diagnostics=True)
        for reference, result in readings.items():
            ox, oy, oz = [float(x) for x in result["origin_world_m"]]
            # Exact distance to the finite front-face rectangle (world x=wall_x).
            # This diagnostic ground truth is logged, not supplied to a controller.
            wall_distance = None if args.empty else 1000 * math.sqrt(
                (ox-args.wall_x)**2 + max(abs(oy)-0.10, 0.0)**2 + max(-oz, oz-0.10, 0.0)**2)
            sensor_rows.append(dict(time_s=time, sensor=reference, relative_signal=result["relative_signal"],
                                    status=result["status"], contributing_rays=result["contributing_rays"],
                                    too_close_rays=result["too_close_rays"],
                                    optical_x_m=ox, optical_y_m=oy, optical_z_m=oz,
                                    wall_front_distance_mm=wall_distance))
        left, right = robot.get_dofs_velocity(controller.wheel_dofs).detach().cpu().numpy().reshape(2)
        motion_rows.append(dict(time_s=time, x_m=current[0], y_m=current[1], z_m=current[2], yaw_rad=unwrapped_yaw,
                                left_rad_s=float(left), right_rad_s=float(right)))
        if round(time/dt) % 10 == 0 and args.show_rays and not args.headless:
            scene.clear_debug_objects()
            for result in readings.values():
                for j in range(0, 256, 32):
                    distance = result["distances_m"][j]
                    length = min(distance, bank.model.knots[-1]/1000)
                    detected = math.isfinite(distance) and bank.model.knots[0]/1000 <= distance <= bank.model.knots[-1]/1000
                    scene.draw_debug_arrow(pos=result["origin_world_m"],
                                           vec=result["directions_world"][j]*length, radius=0.00008,
                                           color=(1.0, 0.45, 0.05, 1.0) if detected else (0.4, 0.4, 0.4, 1.0))
        return readings

    record(0.0, start)
    print(f"Command v={args.v:g} m/s, w={args.w:g} rad/s; 8 sensors x 256 rays at {1/dt:g} Hz.", flush=True)
    print("Constant-command bench: sensor readings do not yet control motion. Close viewer or Ctrl+C to stop.", flush=True)
    previous_status = None
    try:
        for step in range(max(1, round(args.duration/dt))):
            if not args.headless and not scene.viewer.is_alive():
                interrupted = True
                break
            controller.command(args.v, args.w)
            scene.step()
            current = pose(robot)
            unwrapped_yaw += math.atan2(math.sin(current[3]-previous_yaw), math.cos(current[3]-previous_yaw))
            previous_yaw = current[3]
            time = (step+1)*dt
            readings = record(time, current)
            status = tuple(r["status"] for r in readings.values())
            if status != previous_status or (step+1) % 50 == 0:
                signals = " ".join(f"{name}={r['relative_signal']:.3f}" if r["relative_signal"] is not None
                                   else f"{name}=undefined" for name, r in readings.items())
                print(f"t={time:.2f}s x={current[0]:.4f} y={current[1]:.4f} | {signals}", flush=True)
                previous_status = status
    except KeyboardInterrupt:
        interrupted = True
    finally:
        controller.stop()
    # Log the braking phase too, so no motion interval silently loses sensing.
    braking_start = motion_rows[-1]["time_s"]
    command_end = [motion_rows[-1][key] for key in ("x_m", "y_m", "z_m", "yaw_rad")]
    for step in range(50):
        if not args.headless and not scene.viewer.is_alive():
            break
        scene.step()
        current = pose(robot)
        unwrapped_yaw += math.atan2(math.sin(current[3]-previous_yaw), math.cos(current[3]-previous_yaw))
        previous_yaw = current[3]
        record(braking_start+(step+1)*dt, current)
    output = args.output_dir or ROOT / "results" / "drive-ir" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    output.mkdir(parents=True, exist_ok=True)
    write_csv(output / "motion.csv", motion_rows,
              ["time_s", "x_m", "y_m", "z_m", "yaw_rad", "left_rad_s", "right_rad_s"])
    write_csv(output / "sensors.csv", sensor_rows,
              ["time_s", "sensor", "relative_signal", "status", "contributing_rays", "too_close_rays",
               "optical_x_m", "optical_y_m", "optical_z_m", "wall_front_distance_mm"])
    report = dict(genesis_version=version("genesis-world"), sensor_model_id=bank.model.config["model_id"],
                  command=dict(v_m_s=args.v, w_rad_s=args.w), wheel_targets_rad_s=targets,
                  command_duration_s=braking_start, interrupted=interrupted, start_pose_xyz_yaw=start,
                  command_end_pose_xyz_yaw=command_end, final_pose_xyz_yaw=pose(robot),
                  sensor_count=len(references), rays_per_sensor=256, sensor_sampling_hz=1/dt,
                  physics_timestep_s=dt, wall_front_x_m=None if args.empty else args.wall_x,
                  physics_settings=dict(substeps=4, gravity_m_s2=[0, 0, -9.81], wheel_friction=0.8,
                                        floor_friction=0.02, base_and_fixed_caster_friction=0.02,
                                        velocity_gain=0.01, default_armature=0.0,
                                        torque_limit_Nm=config["dynamics_assumptions"]["wheel_joint_effort_limit_Nm"],
                                        self_collision=False),
                  maximum_supported_ray_distance_mm=float(bank.model.knots[-1]),
                  optical_self_exclusion="Only this robot is excluded from IR queries; physics collisions remain active.",
                  wall_distance_definition="Shortest 3D distance from the actual sensor optical midpoint to the finite wall front-face rectangle; diagnostic ground truth only.",
                  sensor_samples_per_channel=len(motion_rows), braking_start_time_s=braking_start,
                  detected_samples={name:sum(r["status"]=="signal" for r in sensor_rows if r["sensor"]==name)
                                    for name in references},
                  limitations="Provisional driving physics and frozen datasheet-based IR model. "
                              "100 Hz step-synchronous sensing is a demo setting, not firmware timing. "
                              "Constant commands: no obstacle avoidance, Bug2 or signal-to-distance conversion.")
    (output / "report.json").write_text(json.dumps(report, indent=2)+"\n")
    if args.plot:
        plot_run(output, motion_rows, sensor_rows, references, None if args.empty else args.wall_x)
    print(f"Results: {output.resolve()}", flush=True)


if __name__ == "__main__":
    main()
