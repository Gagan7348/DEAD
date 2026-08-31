"""
Baseline Ladder: Rung 1 — Naive Dead Reckoning
==============================================
Priority Zero deliverable for PS168.

This script implements naive double-integration of the raw accelerometer data
(without orientation correction or gravity removal) to establish the worst-case
drift baseline.

Expected behavior: Fast, unbounded drift within seconds, as the accelerometer
contains gravity, biases, and is in the device frame rather than the navigation frame.
"""

import os
import sys
import numpy as np
import matplotlib.pyplot as plt

# Add the data/loaders directory to the path so we can import the loader
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'data', 'loaders')))
from iovnbd_loader import load_sequence, gps_to_enu


def run_naive_dr(data: dict) -> dict:
    """Perform naive double integration on raw accelerometer data.

    Args:
        data: Dictionary of sensor arrays from iovnbd_loader.

    Returns:
        Dictionary containing estimated position, velocity, and timestamps.
    """
    ts = data['timestamp_s']
    dt = np.diff(ts, prepend=ts[0])  # time deltas
    dt[0] = np.mean(dt[1:]) if len(dt) > 1 else 0.1 # fill first dt

    accel = data['accel']  # m/s^2
    n = len(ts)

    # State arrays
    velocity = np.zeros((n, 3))
    position = np.zeros((n, 3))

    # Naive double integration loop
    # v[t] = v[t-1] + a[t] * dt
    # p[t] = p[t-1] + v[t] * dt
    # No gravity removal, no orientation correction
    for i in range(1, n):
        # We integrate the raw X, Y (and Z) directly.
        # This will quickly blow up due to gravity and sensor bias.
        velocity[i] = velocity[i-1] + accel[i] * dt[i]
        position[i] = position[i-1] + velocity[i] * dt[i]

    return {
        'timestamp_s': ts,
        'velocity': velocity,
        'position': position
    }


def plot_results(dr_result: dict, true_data: dict, output_path: str):
    """Plot the naive DR trajectory against the ground truth (if available)."""
    plt.figure(figsize=(10, 8))

    # Plot DR trajectory (using device X and Y arbitrarily as East/North for baseline)
    p = dr_result['position']
    plt.plot(p[:, 0], p[:, 1], label='Naive DR (Raw Accel)', color='red', alpha=0.7)

    # Plot Ground Truth if valid GPS is present
    lat = true_data['gps_lat']
    lon = true_data['gps_lon']

    valid_gps = ~np.isnan(lat)
    if np.any(valid_gps):
        # Use first valid GPS point as origin
        first_valid_idx = np.argmax(valid_gps)
        ref_lat = lat[first_valid_idx]
        ref_lon = lon[first_valid_idx]

        east, north = gps_to_enu(lat[valid_gps], lon[valid_gps], ref_lat, ref_lon)
        plt.plot(east, north, label='GPS Ground Truth', color='blue', linewidth=2)
        plt.scatter(east[0], north[0], color='green', marker='o', s=100, label='Start')
        plt.scatter(east[-1], north[-1], color='black', marker='x', s=100, label='End (GPS)')

    plt.scatter(0, 0, color='green', marker='o', s=100) # DR Start is (0,0)
    
    # We expect DR to drift thousands of meters, so let's use a symmetric axis if possible,
    # or just let matplotlib autoscale to show the massive drift.
    plt.title('Rung 1: Naive Dead Reckoning vs Ground Truth\n(Notice the massive drift scale)')
    plt.xlabel('East (meters)')
    plt.ylabel('North (meters)')
    plt.legend()
    plt.grid(True)
    plt.tight_layout()

    # Ensure output directory exists
    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    plt.savefig(output_path, dpi=300)
    print(f"\nSaved Rung 1 plot to: {output_path}")


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: python rung1_naive_dr.py <path_to_iovnbd_csv>")
        sys.exit(1)

    csv_path = sys.argv[1]
    data = load_sequence(csv_path, verbose=True)

    if data is None:
        print("Failed to load sequence data.")
        sys.exit(1)

    print("\nRunning Rung 1 (Naive DR)...")
    dr_result = run_naive_dr(data)

    plot_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'plots'))
    plot_filename = f"rung1_{os.path.splitext(os.path.basename(csv_path))[0]}.png"
    plot_path = os.path.join(plot_dir, plot_filename)

    plot_results(dr_result, data, plot_path)
    
    # Print some drift stats
    drift_distance = np.linalg.norm(dr_result['position'][-1][:2])
    print(f"Final DR distance from start (2D): {drift_distance:,.1f} meters")
    if drift_distance > 10000:
        print("  -> Massive drift confirmed (expected for naive double integration).")
