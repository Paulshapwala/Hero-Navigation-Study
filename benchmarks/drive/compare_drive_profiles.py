"""Compare saved study/official speed sweeps without rerunning physics."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("comparison_dir", type=Path, help="Folder with study/report.json and official/report.json")
    args = parser.parse_args()
    data = {profile: json.loads((args.comparison_dir/profile/"report.json").read_text())
            for profile in ["study", "official"]}
    pairs = list(zip(data["study"]["trials"], data["official"]["trials"], strict=True))
    combined = []
    for old, new in pairs:
        assert (old["v_command_m_s"], old["w_command_rad_s"]) == (new["v_command_m_s"], new["w_command_rad_s"])
        row = dict(v_command_m_s=old["v_command_m_s"], w_command_rad_s=old["w_command_rad_s"])
        for profile, result in [("study", old), ("official", new)]:
            for key in ["v_measured_m_s", "w_measured_rad_s", "v_error_percent", "w_error_percent",
                        "final_yaw_error_rad", "final_position_error_m", "max_tilt_deg",
                        "left_measured_rad_s", "right_measured_rad_s"]:
                row[profile+"_"+key] = result[key]
        combined.append(row)
    with (args.comparison_dir/"comparison.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(combined[0]))
        writer.writeheader()
        writer.writerows(combined)
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout="constrained")
    for column, fixed, requested, measured, error, label in [
        (0, "w_command_rad_s", "v_command_m_s", "v_measured_m_s", "v_error_percent", "Forward speed (m/s)"),
        (1, "v_command_m_s", "w_command_rad_s", "w_measured_rad_s", "w_error_percent", "Yaw rate (rad/s)"),
    ]:
        for profile, color in [("study", "tab:blue"), ("official", "tab:orange")]:
            group = [r for r in data[profile]["trials"] if r[fixed] == 0]
            x = [r[requested] for r in group]
            axes[0,column].plot(x, [r[measured] for r in group], "o-", color=color, label=profile.title()+" settings")
            axes[1,column].plot(x, [r[error] for r in group], "o-", color=color, label=profile.title()+" settings")
        axes[0,column].plot(x, x, "--", color="0.4", label="Ideal")
        axes[0,column].set(xlabel="Requested "+label.lower(), ylabel="Measured "+label.lower())
        axes[1,column].set(xlabel="Requested "+label.lower(), ylabel="Absolute rate error (%)")
        for ax in axes[:,column]:
            ax.grid(alpha=0.25)
            ax.legend(fontsize=8)
    fig.suptitle("Physics settings comparison on the same HeRo model\n10 s per command; rates averaged over final 5 s")
    fig.savefig(args.comparison_dir/"profile-comparison.png", dpi=180)
    fig.savefig(args.comparison_dir/"profile-comparison.pdf")
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), layout="constrained")
    straight = [r for r in combined if r["w_command_rad_s"] == 0]
    curves = [r for r in combined if r["v_command_m_s"] and r["w_command_rad_s"]]
    for profile, color in [("study", "tab:blue"), ("official", "tab:orange")]:
        axes[0].plot([100*r["v_command_m_s"] for r in straight],
                     [abs(r[profile+"_final_yaw_error_rad"])*180/3.141592653589793 for r in straight],
                     "o-", color=color, label=profile.title()+" settings")
        axes[1].plot([100*r["v_command_m_s"] for r in curves],
                     [100*r[profile+"_final_position_error_m"] for r in curves],
                     "o-", color=color, label=profile.title()+" settings")
    axes[0].set(xlabel="Requested straight speed (cm/s)", ylabel="Absolute heading error after 10 s (degrees)")
    axes[1].set(xlabel="Requested curved speed (cm/s), w=0.5 rad/s", ylabel="Endpoint position error after 10 s (cm)")
    for ax in axes:
        ax.grid(alpha=0.25)
        ax.legend()
    fig.suptitle("Path errors: motor-speed tracking is not the same as body-motion accuracy")
    fig.savefig(args.comparison_dir/"path-error-comparison.png", dpi=180)
    plt.close(fig)
    print(f"Saved comparison of {len(combined)} matched commands in {args.comparison_dir}")


if __name__ == "__main__":
    main()
