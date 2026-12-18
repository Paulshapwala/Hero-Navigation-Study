"""Drive the provisional HeRo using constant body commands v and w."""

import argparse
import csv
import json
import math
from pathlib import Path
import sys
from datetime import datetime

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from testbed.physics import ROOT, build_scene, ideal_pose, pose
from testbed.differential_drive import wheel_speeds


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v", type=float, default=0.02, help="Forward speed (m/s)")
    parser.add_argument("--w", "--omega", dest="w", type=float, default=0.0,
                        help="Yaw rate (rad/s), positive turns left")
    parser.add_argument("--duration", type=float, default=5.0, help="Command duration (seconds)")
    parser.add_argument("--physics-profile", choices=["study", "official"], default="study")
    parser.add_argument("--headless", action="store_true", help="Run without a viewer")
    parser.add_argument("--output-dir", type=Path, help="Destination for trajectory.csv and report.json")
    args = parser.parse_args()
    if not all(math.isfinite(x) for x in (args.v, args.w, args.duration)) or args.duration <= 0:
        parser.error("v and w must be finite, and duration must be finite and positive")
    config = json.loads((ROOT / "hero-model" / "sensors.json").read_text())
    radius = config["wheel_geometry"]["rolling_radius_m"]
    separation = config["wheel_geometry"]["centre_separation_m"]
    targets = wheel_speeds(args.v, args.w, radius, separation)
    speed_limit = config["dynamics_assumptions"]["wheel_joint_velocity_limit_rad_s"]
    if max(abs(x) for x in targets) > speed_limit:
        parser.error(f"Command exceeds the URDF wheel speed limit of {speed_limit} rad/s")

    scene, robot, controller, dt = build_scene(config, args.headless, physics_profile=args.physics_profile)
    controller.stop()
    for _ in range(50):
        scene.step()
    start = pose(robot)
    previous_yaw = start[3]
    unwrapped_yaw = previous_yaw
    rows = []
    interrupted = False
    print(f"Command: v={args.v:g} m/s, w={args.w:g} rad/s", flush=True)
    print(f"Wheel targets: left={targets[0]:.6f}, right={targets[1]:.6f} rad/s", flush=True)
    steps = max(1, round(args.duration / dt))
    try:
        for step in range(steps):
            if not args.headless and not scene.viewer.is_alive():
                interrupted = True
                break
            controller.command(args.v, args.w)
            scene.step()
            current = pose(robot)
            unwrapped_yaw += math.atan2(math.sin(current[3]-previous_yaw),
                                       math.cos(current[3]-previous_yaw))
            previous_yaw = current[3]
            time = (step + 1)*dt
            expected = ideal_pose(start, args.v, args.w, time)
            actual_wheels = robot.get_dofs_velocity(controller.wheel_dofs).detach().cpu().numpy().reshape(2)
            rows.append([time, *current[:3], unwrapped_yaw, *expected,
                         *[float(x) for x in actual_wheels]])
            if (step+1) % 100 == 0:
                print(f"t={time:.1f}s: x={current[0]:.4f} m, y={current[1]:.4f} m, "
                      f"yaw change={math.degrees(unwrapped_yaw-start[3]):.2f} deg", flush=True)
    except KeyboardInterrupt:
        interrupted = True
    finally:
        controller.stop()
    # Observe braking separately; trajectory and comparison cover the command only.
    for _ in range(50):
        if not args.headless and not scene.viewer.is_alive():
            break
        scene.step()
    stopped_pose = pose(robot)
    output = args.output_dir or (ROOT / "results" / "ddr" / datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    output.mkdir(parents=True, exist_ok=True)
    with (output / "trajectory.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["time_s", "x_m", "y_m", "z_m", "yaw_rad", "ideal_x_m",
                         "ideal_y_m", "ideal_yaw_rad", "left_rad_s", "right_rad_s"])
        writer.writerows(rows)
    report = {
        "command": {"v_m_s": args.v, "w_rad_s": args.w},
        "wheel_targets_rad_s": targets, "start_pose_xyz_yaw": start,
        "duration_s": len(rows)*dt, "interrupted": interrupted,
        "pose_after_braking_xyz_yaw": stopped_pose,
        "settings": dict(controller.physics_settings, wheel_radius_m=radius, wheel_separation_m=separation),
        "limitations": "Provisional geometry, inertias, friction and motor gains; "
                       "fixed caster proxies use low friction. IR sensing and navigation are not active.",
    }
    if rows:
        last = rows[-1]
        report["final_command_pose_xyz_yaw"] = last[1:5]
        report["ideal_final_xy_yaw"] = last[5:8]
        report["position_error_m"] = math.hypot(last[1]-last[5], last[2]-last[6])
        report["yaw_error_rad"] = last[4]-last[7]
        print(f"Position error vs ideal: {report['position_error_m']:.6f} m; "
              f"yaw error: {math.degrees(report['yaw_error_rad']):.3f} deg", flush=True)
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"Results: {output.resolve()}", flush=True)


if __name__ == "__main__":
    main()
