#!/usr/bin/env python3
"""Make all assignment plots from the CSV files produced by the C++ nodes."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # Works in Docker/SSH without a monitor.
import matplotlib.pyplot as plt


def read_columns(filename):
    with open(filename, newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError(f"{filename} has no data rows")
    return {name: [float(row[name]) for row in rows] for name in rows[0]}


def rmse(actual, predicted):
    return math.sqrt(sum((a - p) ** 2 for a, p in zip(actual, predicted)) / len(actual))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--validation", default="/tmp/model_validation.csv")
    parser.add_argument("--tracking", default="/tmp/mpc_tracking.csv")
    parser.add_argument("--output-dir", default="results")
    args = parser.parse_args()
    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)

    validation = read_columns(args.validation)
    speed_score = rmse(validation["actual_speed"], validation["predicted_speed"])
    rate_score = rmse(validation["actual_yaw_rate"], validation["predicted_yaw_rate"])
    position_score = math.sqrt(sum(e * e for e in validation["position_error"]) /
                               len(validation["position_error"]))

    fig, axes = plt.subplots(4, 1, figsize=(11, 13), sharex=True)
    n = range(len(validation["actual_speed"]))
    axes[0].plot(n, validation["speed_command"], label="Input: requested speed")
    axes[0].plot(n, validation["actual_speed"], label="Output: measured speed")
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].set_title("Identification input and measured output")
    axes[0].legend()
    steering_degrees = [value * 180.0 / math.pi for value in validation["steering_command"]]
    axes[1].plot(n, steering_degrees, label="Input: steering (degrees)")
    axes[1].plot(n, validation["actual_yaw_rate"], label="Output: yaw rate (rad/s)")
    axes[1].set_ylabel("Input / output")
    axes[1].set_title("Steering input and turning output (different units)")
    axes[1].legend()
    axes[2].plot(n, validation["actual_speed"], label="Actual speed")
    axes[2].plot(n, validation["predicted_speed"], "--", label="Predicted speed")
    axes[2].plot(n, validation["actual_yaw_rate"], label="Actual yaw rate")
    axes[2].plot(n, validation["predicted_yaw_rate"], "--", label="Predicted yaw rate")
    axes[2].set_ylabel("Model outputs")
    axes[2].set_title(f"Predictions — speed RMSE {speed_score:.4f} m/s, yaw-rate RMSE {rate_score:.4f} rad/s")
    axes[2].legend(ncol=2)
    axes[3].plot(n, validation["position_error"])
    axes[3].set_ylabel("Position error (m)")
    axes[3].set_xlabel("Validation sample")
    axes[3].set_title(f"One-step position RMSE {position_score:.4f} m")
    fig.tight_layout()
    fig.savefig(output / "system_identification_validation.png", dpi=180)
    plt.close(fig)

    tracking = read_columns(args.tracking)
    cte = tracking["absolute_cross_track_error"]
    cte_rmse = math.sqrt(sum(value * value for value in cte) / len(cte))
    fig, ax = plt.subplots(figsize=(11, 5))
    ax.plot(tracking["time"], cte, label="Absolute cross-track error")
    ax.axhline(1.0, color="red", linestyle="--", label="Assignment limit: 1 m")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Error (m)")
    ax.set_title(f"Path tracking error — RMSE {cte_rmse:.3f} m, max {max(cte):.3f} m")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output / "cross_track_error.png", dpi=180)
    plt.close(fig)

    print(f"Speed RMSE: {speed_score:.6f} m/s")
    print(f"Yaw-rate RMSE: {rate_score:.6f} rad/s")
    print(f"One-step position RMSE: {position_score:.6f} m")
    print(f"Cross-track RMSE: {cte_rmse:.6f} m; maximum: {max(cte):.6f} m")
    print(f"Saved plots in {output.resolve()}")


if __name__ == "__main__":
    main()
