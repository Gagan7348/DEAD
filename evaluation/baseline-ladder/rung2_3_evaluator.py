"""
Baseline Ladder: Rung 2 & 3 Evaluator
=====================================
1. Converts the raw AndroSensor CSV → standardized CSV (via prepare_engine_input.py)
2. Runs the Kotlin EngineRunner CLI (via Gradle) on the standardized CSV
3. Plots the EKF trajectory against GPS ground truth and Rung 1 naive DR
"""

import os
import sys
import subprocess
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'data', 'loaders')))
from iovnbd_loader import load_sequence, gps_to_enu
from prepare_engine_input import convert_to_engine_csv


def run_kotlin_engine(engine_input_csv: str, output_csv: str):
    """Compile and run the Kotlin EngineRunner CLI via Gradle."""
    project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
    gradlew = os.path.join(project_root, "gradlew.bat" if os.name == 'nt' else "gradlew")

    # Gradle --args splits on whitespace, so we must quote paths that contain spaces
    args_str = f'"{engine_input_csv}" "{output_csv}"'
    cmd = [
        gradlew,
        ":engine-core:run",
        f"--args={args_str}",
    ]

    print(f"Executing: {' '.join(cmd)}")
    result = subprocess.run(cmd, cwd=project_root, capture_output=True, text=True)

    if result.returncode != 0:
        print("Error running Kotlin engine:")
        print(result.stdout)
        print(result.stderr)
        return False

    print(result.stdout)
    return True


def plot_comparison(true_data: dict, ekf_csv_path: str, output_plot_path: str):
    """Plot Rung 3 EKF trajectory vs GPS ground truth."""
    fig, axes = plt.subplots(1, 2, figsize=(18, 8))

    # --- Left panel: full comparison ---
    ax = axes[0]

    # Ground truth
    lat = true_data['gps_lat']
    lon = true_data['gps_lon']
    valid_gps = ~np.isnan(lat)
    ref_lat = ref_lon = None
    if np.any(valid_gps):
        first_valid = np.argmax(valid_gps)
        ref_lat, ref_lon = lat[first_valid], lon[first_valid]
        east_gt, north_gt = gps_to_enu(lat[valid_gps], lon[valid_gps], ref_lat, ref_lon)
        ax.plot(east_gt, north_gt, label='GPS Ground Truth', color='blue', linewidth=2.5)
        ax.scatter(east_gt[0], north_gt[0], color='green', marker='o', s=120, zorder=5, label='Start')
        ax.scatter(east_gt[-1], north_gt[-1], color='black', marker='x', s=120, zorder=5, label='End')

    # EKF trajectory
    if os.path.exists(ekf_csv_path):
        ekf_df = pd.read_csv(ekf_csv_path)
        ax.plot(ekf_df['pos_east'], ekf_df['pos_north'],
                label='Rung 3 (EKF + NHC/ZARU)', color='orange', linewidth=1.5, alpha=0.8)
        final_drift = np.sqrt(ekf_df['pos_east'].iloc[-1]**2 + ekf_df['pos_north'].iloc[-1]**2)
        print(f"\nRung 3 Final 2D Drift: {final_drift:,.1f} m")
    else:
        print("WARNING: EKF output CSV not found")

    ax.set_title('Rung 3: EKF + NHC/ZARU vs Ground Truth')
    ax.set_xlabel('East (m)')
    ax.set_ylabel('North (m)')
    ax.legend()
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')

    # --- Right panel: velocity profile ---
    ax2 = axes[1]
    if os.path.exists(ekf_csv_path):
        ekf_df = pd.read_csv(ekf_csv_path)
        speed = np.sqrt(ekf_df['vx']**2 + ekf_df['vy']**2 + ekf_df['vz']**2)
        ax2.plot(ekf_df['timestamp_s'] / 60, speed, color='orange', linewidth=0.5, label='EKF Speed')

    # GPS speed for comparison
    gps_speed = true_data['gps_speed']
    valid_speed = ~np.isnan(gps_speed)
    if np.any(valid_speed):
        ax2.plot(true_data['timestamp_s'][valid_speed] / 60,
                 gps_speed[valid_speed], color='blue', linewidth=0.5, alpha=0.5, label='GPS Speed')

    ax2.set_title('Speed Profile')
    ax2.set_xlabel('Time (min)')
    ax2.set_ylabel('Speed (m/s)')
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    os.makedirs(os.path.dirname(output_plot_path), exist_ok=True)
    plt.savefig(output_plot_path, dpi=300)
    print(f"Saved plot to: {output_plot_path}")


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: python rung2_3_evaluator.py <path_to_raw_iovnbd_csv>")
        sys.exit(1)

    raw_csv = os.path.abspath(sys.argv[1])
    basename = os.path.splitext(os.path.basename(raw_csv))[0]

    output_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'plots'))
    os.makedirs(output_dir, exist_ok=True)

    # Step 1: Convert raw CSV to engine format
    engine_input_csv = os.path.join(output_dir, f"engine_input_{basename}.csv")
    print("=== Step 1: Preparing engine input ===")
    if not convert_to_engine_csv(raw_csv, engine_input_csv):
        sys.exit(1)

    # Step 2: Run Kotlin engine
    ekf_output_csv = os.path.join(output_dir, f"rung3_trajectory_{basename}.csv")
    print("\n=== Step 2: Running Kotlin EKF pipeline ===")
    if not run_kotlin_engine(engine_input_csv, ekf_output_csv):
        print("Kotlin engine failed. Skipping plot.")
        sys.exit(1)

    # Step 3: Load ground truth and plot
    print("\n=== Step 3: Plotting results ===")
    true_data = load_sequence(raw_csv, verbose=False)
    if true_data is None:
        print("Failed to load ground truth.")
        sys.exit(1)

    plot_path = os.path.join(output_dir, f"rung3_{basename}.png")
    plot_comparison(true_data, ekf_output_csv, plot_path)
