"""Measure wheel tracking and body motion over a fixed-physics speed sweep."""

import argparse
import csv
from datetime import datetime
from importlib.metadata import version
import json
import hashlib
import math
from pathlib import Path

from hero_drive_genesis import ROOT, build_scene, ideal_pose, pose


def write_csv(path, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def run_case(scene, robot, controller, dt, v, w, duration, output):
    scene.reset()
    controller.stop()
    for _ in range(round(0.5 / dt)):
        scene.step()
    start = previous = pose(robot)
    unwrapped = start[3]
    rows = []
    targets = controller.command(v, w)
    steps = round(duration/dt)
    for step in range(steps):
        controller.command(v, w)
        scene.step()
        current = pose(robot)
        delta_yaw = math.atan2(math.sin(current[3]-previous[3]),
                               math.cos(current[3]-previous[3]))
        mid_yaw = unwrapped + delta_yaw/2
        unwrapped += delta_yaw
        dx, dy = current[0]-previous[0], current[1]-previous[1]
        left, right = robot.get_dofs_velocity(controller.wheel_dofs).detach().cpu().numpy().reshape(2)
        q = robot.get_quat().detach().cpu().numpy().reshape(4)
        tilt = math.acos(max(-1.0, min(1.0, 1-2*float(q[1]**2+q[2]**2))))
        rows.append(dict(time_s=(step+1)*dt, x_m=current[0], y_m=current[1],
                         z_m=current[2], yaw_rad=unwrapped,
                         vx_body_m_s=(dx*math.cos(mid_yaw)+dy*math.sin(mid_yaw))/dt,
                         vy_body_m_s=(-dx*math.sin(mid_yaw)+dy*math.cos(mid_yaw))/dt,
                         w_rad_s=delta_yaw/dt, left_rad_s=float(left), right_rad_s=float(right),
                         tilt_deg=math.degrees(tilt)))
        previous = current
    controller.stop()
    steady = rows[len(rows)//2:]
    mean = lambda key: sum(r[key] for r in steady)/len(steady)
    actual_v, actual_w = mean("vx_body_m_s"), mean("w_rad_s")
    left, right = mean("left_rad_s"), mean("right_rad_s")
    wheel_v = controller.wheel_radius*(left+right)/2
    wheel_w = controller.wheel_radius*(right-left)/controller.wheel_separation
    ideal = ideal_pose(start, v, w, steps*dt)
    result = dict(v_command_m_s=v, w_command_rad_s=w,
                  v_measured_m_s=actual_v, w_measured_rad_s=actual_w,
                  v_error_percent=abs(actual_v-v)/abs(v)*100 if v else None,
                  w_error_percent=abs(actual_w-w)/abs(w)*100 if w else None,
                  v_from_measured_wheels_m_s=wheel_v, w_from_measured_wheels_rad_s=wheel_w,
                  left_target_rad_s=targets[0], right_target_rad_s=targets[1],
                  left_measured_rad_s=left, right_measured_rad_s=right,
                  lateral_speed_m_s=mean("vy_body_m_s"),
                  final_position_error_m=math.hypot(rows[-1]["x_m"]-ideal[0], rows[-1]["y_m"]-ideal[1]),
                  final_yaw_error_rad=unwrapped-ideal[2],
                  max_tilt_deg=max(r["tilt_deg"] for r in rows),
                  final_z_m=rows[-1]["z_m"], duration_s=steps*dt)
    write_csv(output, rows)
    return result


def plot_results(results, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    linear = [r for r in results if r["w_command_rad_s"] == 0]
    angular = [r for r in results if r["v_command_m_s"] == 0]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout="constrained")
    for column, group, cmd, actual, wheels, error, label in (
        (0, linear, "v_command_m_s", "v_measured_m_s", "v_from_measured_wheels_m_s",
         "v_error_percent", "Forward speed (m/s)"),
        (1, angular, "w_command_rad_s", "w_measured_rad_s", "w_from_measured_wheels_rad_s",
         "w_error_percent", "Yaw rate (rad/s)"),
    ):
        x = [r[cmd] for r in group]
        axes[0,column].plot(x, x, "--", color="0.45", label="Ideal target")
        axes[0,column].plot(x, [r[wheels] for r in group], "s-", label="From actual wheel speeds")
        axes[0,column].plot(x, [r[actual] for r in group], "o-", label="Actual body motion")
        axes[0,column].set(xlabel="Requested "+label.lower(), ylabel="Measured "+label.lower())
        axes[0,column].legend(fontsize=8)
        axes[1,column].plot(x, [r[error] for r in group], "o-", color="tab:red")
        axes[1,column].set(xlabel="Requested "+label.lower(), ylabel="Absolute body-rate error (%)")
        for ax in axes[:,column]:
            ax.grid(alpha=0.25)
    axes[0,0].axvline(0.25, color="tab:green", alpha=0.6, label="Published HeRo speed")
    axes[0,0].legend(fontsize=8)
    fig.suptitle("HeRo: fixed-physics speed sweep\n10 s trials; rate averages over final 5 s")
    fig.savefig(output / "speed-sweep.png", dpi=180)
    fig.savefig(output / "speed-sweep.pdf")
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.8), layout="constrained")
    for i, result in enumerate(results):
        if result["w_command_rad_s"] != 0:
            continue
        with (output / f"trial-{i+1:02d}.csv").open() as file:
            trajectory = list(csv.DictReader(file))
        x0, y0, yaw0 = (float(trajectory[0][k]) for k in ("x_m", "y_m", "yaw_rad"))
        axes[0].plot([float(r["x_m"])-x0 for r in trajectory],
                     [float(r["y_m"])-y0 for r in trajectory],
                     label=f"{100*result['v_command_m_s']:g} cm/s")
        axes[1].plot([float(r["time_s"]) for r in trajectory],
                     [math.degrees(float(r["yaw_rad"])-yaw0) for r in trajectory])
    axes[0].axhline(0, color="0.4", linestyle="--", label="Ideal straight line")
    axes[0].set(xlabel="Forward displacement x (m)", ylabel="Lateral displacement y (m)",
                title="Actual paths for straight commands")
    axes[0].legend(fontsize=8)
    axes[1].axhline(0, color="0.4", linestyle="--")
    axes[1].set(xlabel="Time (s)", ylabel="Heading change (degrees)",
                title="Uncommanded heading drift (same colours)")
    for ax in axes:
        ax.grid(alpha=0.25)
    fig.suptitle("Straight-command drift; lateral and forward axes use different scales")
    fig.savefig(output / "straight-drift.png", dpi=180)
    plt.close(fig)

    curves = [(i, r) for i, r in enumerate(results) if r["v_command_m_s"] and r["w_command_rad_s"]]
    fig, axes = plt.subplots(1, len(curves), figsize=(13, 4.5), layout="constrained", squeeze=False)
    for ax, (i, result) in zip(axes[0], curves):
        with (output / f"trial-{i+1:02d}.csv").open() as file:
            trajectory = list(csv.DictReader(file))
        times = [float(r["time_s"]) for r in trajectory]
        # Settle starts within nanometres/radians of the origin in this reset test.
        # Reconstruct the ideal from the report's known nominal origin.
        ideal = [ideal_pose([0, 0, 0, 0], result["v_command_m_s"], result["w_command_rad_s"], t)
                 for t in times]
        ax.plot([p[0] for p in ideal], [p[1] for p in ideal], "--", color="0.4", label="Ideal")
        ax.plot([float(r["x_m"]) for r in trajectory], [float(r["y_m"]) for r in trajectory],
                label="Genesis")
        ax.scatter([0], [0], color="black", s=18, label="Start")
        ax.scatter([float(trajectory[-1]["x_m"])], [float(trajectory[-1]["y_m"])], s=25)
        ax.set(xlabel="x (m)", ylabel="y (m)",
               title=f"v={100*result['v_command_m_s']:g} cm/s, w={result['w_command_rad_s']:g} rad/s")
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(alpha=0.25)
        ax.legend(fontsize=8)
    fig.suptitle("Curved paths: actual vs ideal over 10 seconds")
    fig.savefig(output / "curved-paths.png", dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--plot-only", type=Path, help="Regenerate plots from an existing result folder")
    args = parser.parse_args()
    if args.plot_only:
        data = json.loads((args.plot_only / "report.json").read_text())
        plot_results(data["trials"], args.plot_only)
        return
    import matplotlib  # Check plotting dependency before running physics.
    output = args.output_dir or ROOT / "results" / "ddr" / ("speed-sweep-"+datetime.now().strftime("%Y%m%d-%H%M%S"))
    output.mkdir(parents=True, exist_ok=True)
    config = json.loads((ROOT / "hero-model" / "sensors.json").read_text())
    radius = config["wheel_geometry"]["rolling_radius_m"]
    separation = config["wheel_geometry"]["centre_separation_m"]
    wheel_limit = config["dynamics_assumptions"]["wheel_joint_velocity_limit_rad_s"]
    v_limit = radius*wheel_limit
    w_limit = 2*v_limit/separation
    published_v = 0.25
    hardware_derived_w = 2*published_v/separation
    cases = [(v, 0.0) for v in (0.01, 0.02, 0.05, 0.1, 0.2, published_v, v_limit)]
    cases += [(0.0, w) for w in (0.1, 0.5, 1.0, 2.0, 4.0, hardware_derived_w, w_limit)]
    # Include curved motion to check whether pure-motion results generalize.
    cases += [(0.01, 0.5), (0.1, 0.5), (0.25, 0.5)]
    scene, robot, controller, dt = build_scene(config, headless=True)
    results = []
    for index, (v, w) in enumerate(cases):
        print(f"Trial {index+1}/{len(cases)}: v={v:.6g}, w={w:.6g}", flush=True)
        result = run_case(scene, robot, controller, dt, v, w, 10.0,
                          output / f"trial-{index+1:02d}.csv")
        results.append(result)
        write_csv(output / "summary.csv", results)
        print(f"  measured v={result['v_measured_m_s']:.6f}, w={result['w_measured_rad_s']:.6f}; "
              f"max tilt={result['max_tilt_deg']:.2f} deg", flush=True)
    metadata = dict(
        genesis_version=version("genesis-world"), trials=results,
        protocol="17 trials, 10 seconds each; reset scene and settle for 0.5 seconds before each; "
                 "mean rates from final 5 seconds. No physics settings changed. One run per command.",
        published_linear_speed_m_s=published_v,
        published_source="https://verlab.github.io/hero_common/materials/",
        configured_model_linear_limit_m_s=v_limit,
        configured_model_angular_limit_rad_s=w_limit,
        angular_rate_from_published_speed_and_model_track_rad_s=hardware_derived_w,
        limits_note="Derived limits assume ideal no-slip rolling and both wheels at opposite maximum speeds "
                    "for rotation. Angular values are not measured or published hardware limits.",
        physics_source="simulations/hero_drive_genesis.py:build_scene",
        physics_settings=dict(gravity_m_s2=[0,0,-9.81], dt_s=dt, substeps=4,
                              wheel_friction=0.8, floor_friction=0.02,
                              base_and_fixed_caster_friction=0.02, velocity_gain=0.01,
                              torque_limit_Nm=0.1, default_armature=0.0,
                              self_collision=False, geometry=config["wheel_geometry"],
                              dynamics=config["dynamics_assumptions"]),
        source_sha256={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in (ROOT/"simulations/hero_drive_genesis.py",
                                 ROOT/"controllers/ddr_controller.py", ROOT/"hero-model/hero.urdf")},
    )
    (output / "report.json").write_text(json.dumps(metadata, indent=2)+"\n")
    plot_results(results, output)
    print(f"Results: {output.resolve()}", flush=True)


if __name__ == "__main__":
    main()
