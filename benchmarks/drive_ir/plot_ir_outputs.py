"""Plot the eight IR channels saved by hero_drive_ir_genesis.py."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def plot_distance(run_dir, rows, report, grouped, names, positions, colors):
    if not rows or "wall_front_distance_mm" not in rows[0] or not rows[0]["wall_front_distance_mm"]:
        raise ValueError("This run has no exact wall-distance log; rerun the combined test with a wall.")
    fig, axes = plt.subplots(1, 2, figsize=(13, 5), sharey=True, layout="constrained")
    summary = {}
    for i, (name, position) in enumerate(zip(names, positions)):
        channel = grouped[name]
        distances = [float(r["wall_front_distance_mm"]) for r in channel]
        signals = [float(r["relative_signal"]) if r["relative_signal"] else float("nan") for r in channel]
        for ax in axes:
            # Preserve acquisition order: contact and rotation can make distance
            # nonmonotonic. Sorting would hide that behaviour.
            ax.plot(distances, signals, color=colors[i % len(colors)],
                    linewidth=1.6, marker=".", markersize=2, label=f"{name} ({position.lower()})")
        first = next((r for r in channel if r["status"] == "signal"), None)
        summary[name] = dict(minimum_wall_distance_mm=min(distances), maximum_wall_distance_mm=max(distances),
                             first_detection_distance_mm=float(first["wall_front_distance_mm"]) if first else None)
    axes[0].set(title="Complete approach", xlim=(0, max(float(r["wall_front_distance_mm"]) for r in rows)*1.02))
    axes[1].set(title="Close-range detail", xlim=(0, 20))
    axes[0].set_ylabel("Relative IR signal (dimensionless)")
    for ax in axes:
        ax.set_xlabel("Actual optical-centre distance to wall front face (mm)")
        ax.set_ylim(-0.025, max(1.05, max(float(r["relative_signal"]) for r in rows if r["relative_signal"])*1.05))
        ax.grid(alpha=0.25)
    axes[0].legend(fontsize=8, ncol=2)
    fig.suptitle(f"HeRo IR outputs vs measured wall distance — v={100*report['command']['v_m_s']:g} cm/s\n"
                 "Approach runs from right to left; each sensor uses its own live 3D optical origin")
    for ext in ["png", "pdf"]:
        fig.savefig(run_dir / f"sensor-vs-wall-distance.{ext}", dpi=180)
    plt.close(fig)
    (run_dir / "sensor-distance-summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    print(json.dumps(summary, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path, help="Folder containing sensors.csv and report.json")
    parser.add_argument("--distance", action="store_true", help="Plot against exact optical-centre wall distance")
    args = parser.parse_args()
    report = json.loads((args.run_dir / "report.json").read_text())
    with (args.run_dir / "sensors.csv").open() as file:
        rows = list(csv.DictReader(file))
    names = ["P6", "P7", "P5", "P3", "P0", "P1", "P2", "P4"]
    positions = ["Front", "Front-left", "Left", "Rear-left", "Rear", "Rear-right", "Right", "Front-right"]
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    grouped = {name: [r for r in rows if r["sensor"] == name] for name in names}
    if not all(grouped.values()):
        raise ValueError("Expected all eight IR channels")
    if args.distance:
        plot_distance(args.run_dir, rows, report, grouped, names, positions, colors)
        return
    end = max(float(r["time_s"]) for r in rows)
    braking = report["braking_start_time_s"]
    maximum = max(float(r["relative_signal"]) for r in rows if r["relative_signal"])
    fig, axes = plt.subplots(4, 2, figsize=(12, 11), sharex=True, sharey=True, layout="constrained")
    summary = {}
    for i, (name, position, ax) in enumerate(zip(names, positions, axes.flat)):
        channel = grouped[name]
        times = [float(r["time_s"]) for r in channel]
        values = [float(r["relative_signal"]) if r["relative_signal"] else float("nan") for r in channel]
        ax.plot(times, values, color=colors[i % len(colors)], linewidth=1.8)
        if end > braking:
            ax.axvspan(braking, end, color="0.85", alpha=0.6)
            ax.axvline(braking, color="0.5", linestyle="--", linewidth=0.8)
        undefined = [float(r["time_s"]) for r in channel if r["status"] == "too_close_unsupported"]
        if undefined:
            ax.scatter(undefined, [-0.02]*len(undefined), color="red", marker="x", s=12,
                       label="Undefined: too close")
            ax.legend(fontsize=8)
        ax.set(title=f"{name} — {position}", xlim=(0, end), ylim=(-0.03, max(1.05, maximum*1.06)))
        ax.grid(alpha=0.25)
        detection = next((float(r["time_s"]) for r in channel if r["status"] == "signal"), None)
        defined = [float(r["relative_signal"]) for r in channel if r["relative_signal"]]
        summary[name] = dict(samples=len(channel), first_detection_s=detection,
                             maximum_relative_signal=max(defined), undefined_samples=len(undefined))
    fig.supxlabel("Simulation time after settling (s)")
    fig.supylabel("Relative IR signal (dimensionless; not distance or ADC counts)")
    v, w = report["command"]["v_m_s"], report["command"]["w_rad_s"]
    fig.suptitle(f"HeRo sensor outputs — v={100*v:g} cm/s, w={w:g} rad/s\n"
                 "Same vertical scale for all channels; shaded interval is braking", fontsize=14)
    for ext in ["png", "pdf"]:
        fig.savefig(args.run_dir / f"sensor-outputs.{ext}", dpi=180)
    plt.close(fig)
    (args.run_dir / "sensor-output-summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
