"""
Baseline Ladder: Rung Evaluator
===============================
1. Converts the raw AndroSensor CSV → standardized CSV (via prepare_engine_input.py)
2. Runs the Kotlin EngineRunner CLI (via Gradle) on the standardized CSV
3. Plots the trajectory against GPS ground truth.
Supports Rung 3 (Classical EKF) and Rung 4 (ML Velocity EKF).
"""

import os
import sys
import argparse
import subprocess
from typing import Tuple, Optional, Dict
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'data', 'loaders')))
from iovnbd_loader import load_sequence, gps_to_enu
from prepare_engine_input import convert_to_engine_csv


def run_kotlin_engine(engine_input_csv: str, output_csv: str, onnx_model_path: str = "", simulate_outage: bool = False, graph_csv_path: str = "", simulate_trailblaze: bool = False):
    """Compile and run the Kotlin EngineRunner CLI via Gradle."""
    project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
    gradlew = os.path.join(project_root, "gradlew.bat" if os.name == 'nt' else "gradlew")

    env = os.environ.copy()
    if 'JAVA_HOME' not in env or not os.path.exists(env.get('JAVA_HOME', '')):
        for jdk_candidate in [r"C:\Users\avani\.jdks\jbr-21.0.11", r"E:\android studio\jbr", r"C:\Program Files\Java\jdk-21"]:
            if os.path.exists(jdk_candidate):
                env['JAVA_HOME'] = jdk_candidate
                break

    args_str = f'"{engine_input_csv}" "{output_csv}"'
    if onnx_model_path:
        args_str += f' "{onnx_model_path}"'
    else:
        args_str += ' ""'
        
    if simulate_outage:
        args_str += ' "true"'
    else:
        args_str += ' "false"'
        
    if graph_csv_path:
        args_str += f' "{graph_csv_path}"'
    else:
        args_str += ' ""'
        
    if simulate_trailblaze:
        args_str += ' "true"'
    else:
        args_str += ' "false"'
        
    cmd = [
        gradlew,
        ":engine-core:run",
        f"--args={args_str}",
    ]

    print(f"Executing: {' '.join(cmd)}")
    result = subprocess.run(cmd, cwd=project_root, env=env, capture_output=True, text=True)

    if result.returncode != 0:
        print("Error running Kotlin engine:")
        print(result.stdout)
        print(result.stderr)
        return False

    print(result.stdout)
    return True


def plot_comparison(true_data: dict, ekf_csv_path: str, output_plot_path: str, title: str, simulate_outage: bool, matched_csv_path: str = ""):
    """Plot EKF trajectory vs GPS ground truth, with optional map-matched overlay."""
    fig, axes = plt.subplots(1, 2, figsize=(18, 8))

    # --- Left panel: full comparison ---
    ax = axes[0]

    # Ground truth
    east_gt = true_data.get('east')
    north_gt = true_data.get('north')
    t_sec = true_data.get('timestamp_s')

    if east_gt is None or north_gt is None:
        lat = true_data.get('gps_lat')
        lon = true_data.get('gps_lon')
        if lat is not None and lon is not None:
            valid_gps = ~np.isnan(lat)
            if np.any(valid_gps):
                first_valid = np.argmax(valid_gps)
                ref_lat, ref_lon = lat[first_valid], lon[first_valid]
                east_gt, north_gt = gps_to_enu(lat[valid_gps], lon[valid_gps], ref_lat, ref_lon)
                t_sec = true_data['timestamp_s'][valid_gps]

    if east_gt is not None and len(east_gt) > 0:
        valid_idx = ~np.isnan(east_gt) & ~np.isnan(north_gt)
        e_valid = np.array(east_gt)[valid_idx]
        n_valid = np.array(north_gt)[valid_idx]
        t_valid = np.array(t_sec)[valid_idx] if t_sec is not None else None

        ax.plot(e_valid, n_valid, label='GPS Ground Truth', color='blue', linewidth=2.0)
        ax.scatter(e_valid[0], n_valid[0], color='green', marker='o', s=120, zorder=5, label='Start')
        ax.scatter(e_valid[-1], n_valid[-1], color='black', marker='x', s=120, zorder=5, label='End')

        # Highlight outage zone if simulating (1500s to 3500s)
        if simulate_outage and t_valid is not None:
            outage_mask = (t_valid >= 1500) & (t_valid <= 3500)
            if np.any(outage_mask):
                ax.plot(e_valid[outage_mask], n_valid[outage_mask], label='Simulated Outage (GNSS Denied)', color='red', linewidth=3.0, alpha=0.6, linestyle='--')

    # EKF trajectory
    if os.path.exists(ekf_csv_path):
        ekf_df = pd.read_csv(ekf_csv_path)
        ax.plot(ekf_df['pos_east'], ekf_df['pos_north'],
                label='EKF Trajectory', color='orange', linewidth=1.5, alpha=0.85)
        
        if east_gt is not None and len(east_gt) > 0:
            valid_mask = ~np.isnan(east_gt) & ~np.isnan(north_gt)
            last_gt_e = np.array(east_gt)[valid_mask][-1]
            last_gt_n = np.array(north_gt)[valid_mask][-1]
            final_err = np.sqrt((ekf_df['pos_east'].iloc[-1] - last_gt_e)**2 + 
                                (ekf_df['pos_north'].iloc[-1] - last_gt_n)**2)
            print(f"\nFinal Error from GT: {final_err:,.1f} m")
        else:
            final_err = np.sqrt(ekf_df['pos_east'].iloc[-1]**2 + ekf_df['pos_north'].iloc[-1]**2)
            print(f"\nFinal distance from start: {final_err:,.1f} m")
    else:
        print("WARNING: EKF output CSV not found")

    # Map-matched trajectory overlay
    if matched_csv_path and os.path.exists(matched_csv_path):
        matched_df = pd.read_csv(matched_csv_path)
        ax.plot(matched_df['snapped_east'], matched_df['snapped_north'],
                label='Map-Matched (Viterbi)', color='limegreen', linewidth=2.0, linestyle='-', marker='.', markersize=3, zorder=4)
        avg_dist = matched_df['dist_to_edge'].mean()
        print(f"Average snap distance to road: {avg_dist:.1f} m")

    ax.set_title(title)
    ax.set_xlabel('East (m)')
    ax.set_ylabel('North (m)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')

    # --- Right panel: velocity profile ---
    ax2 = axes[1]
    if os.path.exists(ekf_csv_path):
        ekf_df = pd.read_csv(ekf_csv_path)
        speed = np.sqrt(ekf_df['vx']**2 + ekf_df['vy']**2 + ekf_df['vz']**2)
        ax2.plot(ekf_df['timestamp_s'] / 60, speed, color='orange', linewidth=0.7, label='EKF Speed')

    # GPS speed for comparison
    gps_speed = true_data.get('gps_speed')
    if gps_speed is not None and np.any(~np.isnan(gps_speed)):
        valid_speed = ~np.isnan(gps_speed)
        t_sp = np.array(true_data['timestamp_s'])[valid_speed] / 60
        ax2.plot(t_sp, np.array(gps_speed)[valid_speed], color='blue', linewidth=0.7, alpha=0.6, label='GPS Speed')
    elif east_gt is not None and t_sec is not None:
        # Derive GPS speed from ENU differences
        valid_idx = ~np.isnan(east_gt) & ~np.isnan(north_gt)
        e_pts = np.array(east_gt)[valid_idx]
        n_pts = np.array(north_gt)[valid_idx]
        t_pts = np.array(t_sec)[valid_idx]
        if len(t_pts) > 1:
            dt = np.diff(t_pts)
            dt[dt == 0] = 0.1
            d_dist = np.sqrt(np.diff(e_pts)**2 + np.diff(n_pts)**2)
            derived_speed = d_dist / dt
            ax2.plot(t_pts[1:] / 60, derived_speed, color='blue', linewidth=0.7, alpha=0.6, label='GPS Speed')

    # Shade outage area in velocity plot (1500s = 25.0 min, 3500s = 58.33 min)
    if simulate_outage:
        ax2.axvspan(1500/60, 3500/60, color='red', alpha=0.15, label='GNSS Outage (25m - 58m)')

    ax2.set_title('Speed Profile')
    ax2.set_xlabel('Time (min)')
    ax2.set_ylabel('Speed (m/s)')
    ax2.set_ylim(bottom=0)
    ax2.legend(loc='upper right')
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    os.makedirs(os.path.dirname(output_plot_path), exist_ok=True)
    plt.savefig(output_plot_path, dpi=300)
    print(f"Saved plot to: {output_plot_path}")


def load_dataset_or_engine_csv(csv_path: str) -> Tuple[dict, str]:
    """Load ground truth from either a raw AndroSensor CSV or an engine_input CSV."""
    df = pd.read_csv(csv_path)
    
    # Check if this is already an engine input CSV
    if 'gps_east' in df.columns and 'gps_north' in df.columns:
        east = pd.to_numeric(df['gps_east'], errors='coerce').values
        north = pd.to_numeric(df['gps_north'], errors='coerce').values
        ts = pd.to_numeric(df['timestamp_s'], errors='coerce').values
        
        # Calculate speed accurately across distinct GPS fixes
        speed = np.full_like(ts, np.nan)
        valid_gps = ~np.isnan(east) & ~np.isnan(north)
        
        # Identify indices where GPS fix actually changes
        changes = np.concatenate(([True], (np.diff(east) != 0) | (np.diff(north) != 0)))
        distinct_idx = np.where(valid_gps & changes)[0]
        if len(distinct_idx) > 1:
            d_t = np.diff(ts[distinct_idx])
            d_d = np.sqrt(np.diff(east[distinct_idx])**2 + np.diff(north[distinct_idx])**2)
            valid_dt = (d_t >= 0.2) & (d_t <= 10.0)
            distinct_speeds = np.zeros(len(distinct_idx))
            for i, ok in enumerate(valid_dt):
                if ok:
                    distinct_speeds[i + 1] = d_d[i] / d_t[i]
                else:
                    distinct_speeds[i + 1] = distinct_speeds[i]
            # Clip outlier noise
            distinct_speeds = np.clip(distinct_speeds, 0.0, 35.0)
            # Smoothly interpolate across all timestamps
            speed = np.interp(ts, ts[distinct_idx], distinct_speeds)
            
        data = {
            'timestamp_s': ts,
            'east': east,
            'north': north,
            'gps_speed': speed,
        }
        return data, csv_path
    
    # Otherwise load with iovnbd_loader
    data = load_sequence(csv_path, verbose=False)
    return data, ""


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Evaluate Kotlin EKF Pipeline.")
    parser.add_argument("csv_path", help="Path to IO-VNBD CSV or engine_input CSV")
    parser.add_argument("--rung", type=int, choices=[3, 4, 5, 6, 7], default=3, help="Rung level to execute (3=Classical, 4=ML, 5=Outage, 6=MapMatch, 7=Trailblaze)")
    
    args = parser.parse_args()

    input_csv = os.path.abspath(args.csv_path)
    raw_name = os.path.splitext(os.path.basename(input_csv))[0]
    basename = raw_name.replace("engine_input_", "")

    output_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'plots'))
    os.makedirs(output_dir, exist_ok=True)

    # Step 1: Prepare engine input
    true_data, existing_engine_csv = load_dataset_or_engine_csv(input_csv)
    if existing_engine_csv:
        engine_input_csv = existing_engine_csv
    else:
        engine_input_csv = os.path.join(output_dir, f"engine_input_{basename}.csv")
        print("=== Step 1: Preparing engine input ===")
        if not convert_to_engine_csv(input_csv, engine_input_csv):
            sys.exit(1)

    # Determine ONNX model path and config
    onnx_path = ""
    simulate_outage = False
    simulate_trailblaze = False
    graph_csv_path = ""
    title = 'Rung 3: Classical EKF + NHC/ZARU vs Ground Truth'
    
    if args.rung == 4:
        onnx_path = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'ml', 'models', 'velocity_model.onnx'))
        title = 'Rung 4: ML Velocity EKF vs Ground Truth'
        if not os.path.exists(onnx_path):
            print(f"ERROR: ONNX model not found for Rung 4 at {onnx_path}")
            sys.exit(1)
    elif args.rung == 5:
        onnx_path = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'ml', 'models', 'velocity_model.onnx'))
        simulate_outage = True
        title = 'Rung 5: GNSS Outage Simulation (25m - 58m) -> State Machine Recovery'
    elif args.rung == 6:
        # Generate the road graph from GPS ground truth
        from generate_road_graph import generate_road_graph
        graph_csv_path = os.path.join(output_dir, f"road_graph_{basename}.csv")
        print("\n=== Step 1b: Generating road graph from GPS ground truth ===")
        if not generate_road_graph(input_csv, graph_csv_path, spacing_meters=30.0):
            print("Failed to generate road graph.")
            sys.exit(1)
        title = 'Rung 6: HMM Map Matching (Viterbi) vs Ground Truth'
    elif args.rung == 7:
        simulate_trailblaze = True
        title = 'Rung 7: Trailblaze Mode (Record <2500s, Retrace >2500s)'

    # Step 2: Run Kotlin engine
    ekf_output_csv = os.path.join(output_dir, f"rung{args.rung}_trajectory_{basename}.csv")
    print(f"\n=== Step 2: Running Kotlin EKF pipeline for Rung {args.rung} ===")
    if not run_kotlin_engine(engine_input_csv, ekf_output_csv, onnx_path, simulate_outage, graph_csv_path, simulate_trailblaze):
        print("Kotlin engine failed. Skipping plot.")
        sys.exit(1)

    # Step 3: Plot results
    print("\n=== Step 3: Plotting results ===")
    if true_data is None:
        print("Failed to load ground truth.")
        sys.exit(1)

    matched_csv = ""
    if args.rung in [6, 7]:
        matched_csv = os.path.join(output_dir, f"rung{args.rung}_trajectory_{basename}_matched.csv")

    plot_path = os.path.join(output_dir, f"rung{args.rung}_{basename}.png")
    plot_comparison(true_data, ekf_output_csv, plot_path, title, simulate_outage, matched_csv)

    # Also save with 5-51 name if evaluating S-S1 for convenience
    if "S-S1" in basename:
        alt_plot_path = os.path.join(output_dir, f"rung{args.rung}_5-51.png")
        import shutil
        shutil.copyfile(plot_path, alt_plot_path)
        print(f"Also saved alias plot to: {alt_plot_path}")

