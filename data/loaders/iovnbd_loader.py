"""
IO-VNBD Dataset Loader
======================
Loads smartphone sensor data from the IO-VNBD dataset (Onyekpe et al., 2020).
Dataset: https://github.com/onyekpeu/IO-VNBD
Paper:   https://arxiv.org/abs/2005.01701

The IO-VNBD dataset contains CSV files recorded using the AndroSensor app
on 3 smartphones (Huawei P20 Pro, Moto G7 Power, BlackBerry Priv) at 10Hz.

Data is organized as:
  IO-VNBD/
    Synchronised V abd S datasets/
      Categorised IOVNB Dataset/     <- driving scenarios (bumps, braking, etc.)
      Uncategorised IOVNB Dataset/   <- general driving sequences
    Unsynchronised V and S Dataset/  <- additional unsynchronized data

AndroSensor CSV columns (typical format):
  The sensor CSV contains columns for accelerometer (x,y,z), gyroscope (x,y,z),
  magnetometer (x,y,z), GPS latitude, GPS longitude, GPS speed, GPS altitude,
  and various other sensor readings including barometric pressure, light, etc.

  The exact column names vary by file. This loader auto-detects columns by
  pattern matching on known AndroSensor column name variants.
"""

import os
import glob
import numpy as np
import pandas as pd
from typing import Optional, Tuple, List, Dict
from dataclasses import dataclass


@dataclass
class SensorSample:
    """Python equivalent of the Kotlin RawSensorSample contract (§4.3).

    Timestamps here are relative seconds from the start of the sequence
    (since the CSV uses wall-clock time, not boot-time).
    For the IO-VNBD evaluation pipeline, relative time is sufficient.
    """
    timestamp_s: float           # seconds from sequence start
    accel_x: float               # m/s^2, device frame
    accel_y: float               # m/s^2, device frame
    accel_z: float               # m/s^2, device frame
    gyro_x: float                # rad/s, device frame
    gyro_y: float                # rad/s, device frame
    gyro_z: float                # rad/s, device frame
    mag_x: Optional[float]       # µT, device frame (may be NaN)
    mag_y: Optional[float]       # µT, device frame
    mag_z: Optional[float]       # µT, device frame
    gps_lat: Optional[float]     # degrees, WGS84 (NaN if unavailable)
    gps_lon: Optional[float]     # degrees, WGS84
    gps_alt: Optional[float]     # meters above sea level
    gps_speed: Optional[float]   # m/s


# Known column name patterns for AndroSensor CSV files.
# The dataset has varying column names across files — match flexibly.
COLUMN_PATTERNS = {
    'accel_x': [
        'ACCELEROMETER X (m/s²)',
        'ACCELEROMETER X (m/s^2)',
        'Accelerometer X',
        'accel_x',
        'ax',
    ],
    'accel_y': [
        'ACCELEROMETER Y (m/s²)',
        'ACCELEROMETER Y (m/s^2)',
        'Accelerometer Y',
        'accel_y',
        'ay',
    ],
    'accel_z': [
        'ACCELEROMETER Z (m/s²)',
        'ACCELEROMETER Z (m/s^2)',
        'Accelerometer Z',
        'accel_z',
        'az',
    ],
    'gyro_x': [
        'GYROSCOPE X (rad/s)',
        'Gyroscope X',
        'gyro_x',
        'gx',
    ],
    'gyro_y': [
        'GYROSCOPE Y (rad/s)',
        'Gyroscope Y',
        'gyro_y',
        'gy',
    ],
    'gyro_z': [
        'GYROSCOPE Z (rad/s)',
        'Gyroscope Z',
        'gyro_z',
        'gz',
    ],
    'mag_x': [
        'MAGNETIC FIELD X (µT)',
        'MAGNETIC FIELD X (uT)',
        'Magnetic Field X',
        'mag_x',
        'mx',
    ],
    'mag_y': [
        'MAGNETIC FIELD Y (µT)',
        'MAGNETIC FIELD Y (uT)',
        'Magnetic Field Y',
        'mag_y',
        'my',
    ],
    'mag_z': [
        'MAGNETIC FIELD Z (µT)',
        'MAGNETIC FIELD Z (uT)',
        'Magnetic Field Z',
        'mag_z',
        'mz',
    ],
    'gps_lat': [
        'LOCATION Latitude : ',
        'LOCATION Latitude :',
        'LOCATION Latitude',
        'Latitude',
        'latitude',
        'lat',
    ],
    'gps_lon': [
        'LOCATION Longitude : ',
        'LOCATION Longitude :',
        'LOCATION Longitude',
        'Longitude',
        'longitude',
        'lon',
    ],
    'gps_alt': [
        'LOCATION Altitude ( m)',
        'LOCATION Altitude (m)',
        'LOCATION Altitude',
        'Altitude',
        'altitude',
        'alt',
    ],
    'gps_speed': [
        'LOCATION Speed ( Kmh)',
        'LOCATION Speed (Kmh)',
        'LOCATION Speed (km/h)',
        'LOCATION Speed',
        'Speed',
        'speed',
    ],
}


def _find_column(df_columns: List[str], patterns: List[str]) -> Optional[str]:
    """Find the first matching column name from a list of patterns."""
    # Strip whitespace from column names for matching
    col_map = {c.strip(): c for c in df_columns}
    for pattern in patterns:
        pattern_stripped = pattern.strip()
        # Exact match first
        if pattern_stripped in col_map:
            return col_map[pattern_stripped]
        # Case-insensitive match
        for col_stripped, col_orig in col_map.items():
            if col_stripped.lower() == pattern_stripped.lower():
                return col_orig
    # Substring match as last resort
    for pattern in patterns:
        pat_lower = pattern.strip().lower()
        for col_stripped, col_orig in col_map.items():
            if pat_lower in col_stripped.lower():
                return col_orig
    return None


def load_androsensor_csv(filepath: str, verbose: bool = True) -> Optional[pd.DataFrame]:
    """Load an AndroSensor CSV file and normalize column names.

    Args:
        filepath: Path to the CSV file.
        verbose: If True, print column mapping diagnostics.

    Returns:
        DataFrame with standardized columns, or None if essential columns are missing.
    """
    # Try different encodings and separators
    df = None
    for encoding in ['utf-8', 'latin-1', 'cp1252']:
        for sep in [',', ';', '\t']:
            try:
                df = pd.read_csv(filepath, encoding=encoding, sep=sep,
                                 on_bad_lines='skip', low_memory=False)
                if len(df.columns) > 3:  # Sanity check — real data has many columns
                    break
                df = None
            except Exception:
                continue
        if df is not None:
            break

    if df is None:
        if verbose:
            print(f"  [ERROR] Could not parse: {filepath}")
        return None

    if verbose:
        print(f"  Loaded {len(df)} rows, {len(df.columns)} columns from {os.path.basename(filepath)}")

    # Map columns
    column_mapping = {}
    missing_essential = []

    for target_name, patterns in COLUMN_PATTERNS.items():
        found_col = _find_column(list(df.columns), patterns)
        if found_col is not None:
            column_mapping[found_col] = target_name
        elif target_name in ['accel_x', 'accel_y', 'accel_z']:
            missing_essential.append(target_name)

    if missing_essential:
        if verbose:
            print(f"  [WARN] Missing essential columns: {missing_essential}")
            print(f"  Available columns: {list(df.columns)[:15]}...")
        return None

    # Rename matched columns
    df = df.rename(columns=column_mapping)

    if verbose:
        mapped = [f"{v} ← {k}" for k, v in column_mapping.items()]
        print(f"  Mapped {len(mapped)} columns")

    return df


def extract_sensor_data(df: pd.DataFrame) -> Dict[str, np.ndarray]:
    """Extract and clean sensor arrays from a loaded DataFrame.

    Returns dict with keys: timestamp_s, accel (Nx3), gyro (Nx3),
    mag (Nx3), gps_lat, gps_lon, gps_alt, gps_speed.
    """
    n = len(df)

    # Create timestamps — assume 10Hz if no explicit timestamp column
    # AndroSensor files sometimes have a timestamp column
    time_col = _find_column(list(df.columns), [
        'Time since start in ms',
        'TIMESTAMP',
        'Timestamp',
        'time',
    ])
    if time_col is not None and time_col in df.columns:
        # Convert ms to seconds
        ts = pd.to_numeric(df[time_col], errors='coerce').values
        if np.nanmax(ts) > 1e6:  # Likely milliseconds
            ts = ts / 1000.0
        elif np.nanmax(ts) > 1e3:  # Likely seconds already
            pass
        else:
            ts = np.arange(n) * 0.1  # Fallback to 10Hz
        ts = ts - ts[0]  # Make relative
    else:
        ts = np.arange(n) * 0.1  # 10Hz assumed

    def safe_col(name: str) -> np.ndarray:
        if name in df.columns:
            return pd.to_numeric(df[name], errors='coerce').values
        return np.full(n, np.nan)

    # Accelerometer (required)
    accel = np.column_stack([
        safe_col('accel_x'),
        safe_col('accel_y'),
        safe_col('accel_z'),
    ])

    # Gyroscope (optional but expected)
    gyro = np.column_stack([
        safe_col('gyro_x'),
        safe_col('gyro_y'),
        safe_col('gyro_z'),
    ])

    # Magnetometer (optional)
    mag = np.column_stack([
        safe_col('mag_x'),
        safe_col('mag_y'),
        safe_col('mag_z'),
    ])

    # GPS speed — convert km/h to m/s if needed
    gps_speed = safe_col('gps_speed')
    if np.nanmax(gps_speed) > 50:  # Likely km/h (no vehicle goes >50 m/s = 180 km/h routinely)
        gps_speed = gps_speed / 3.6

    return {
        'timestamp_s': ts,
        'accel': accel,
        'gyro': gyro,
        'mag': mag,
        'gps_lat': safe_col('gps_lat'),
        'gps_lon': safe_col('gps_lon'),
        'gps_alt': safe_col('gps_alt'),
        'gps_speed': gps_speed,
    }


def find_csv_files(dataset_root: str) -> List[str]:
    """Recursively find all CSV files in the dataset directory."""
    csv_files = []
    for pattern in ['**/*.csv', '**/*.CSV']:
        csv_files.extend(glob.glob(os.path.join(dataset_root, pattern), recursive=True))
    return sorted(set(csv_files))


def load_sequence(filepath: str, verbose: bool = True) -> Optional[Dict[str, np.ndarray]]:
    """Load a single IO-VNBD sequence file and return cleaned sensor arrays.

    This is the main entry point for the evaluation pipeline.

    Args:
        filepath: Path to a CSV file from the IO-VNBD dataset.
        verbose: Print diagnostics.

    Returns:
        Dictionary of sensor arrays (see extract_sensor_data), or None if load fails.
    """
    if verbose:
        print(f"\nLoading sequence: {os.path.basename(filepath)}")

    df = load_androsensor_csv(filepath, verbose=verbose)
    if df is None:
        return None

    data = extract_sensor_data(df)

    # Basic sanity checks
    n_samples = len(data['timestamp_s'])
    n_valid_accel = np.sum(~np.isnan(data['accel'][:, 0]))
    n_valid_gps = np.sum(~np.isnan(data['gps_lat']))

    if verbose:
        duration_s = data['timestamp_s'][-1] - data['timestamp_s'][0]
        print(f"  Duration: {duration_s:.1f}s ({duration_s/60:.1f} min)")
        print(f"  Samples: {n_samples} ({n_valid_accel} valid accel, {n_valid_gps} valid GPS)")

    if n_valid_accel < 100:
        if verbose:
            print(f"  [SKIP] Too few valid accelerometer samples")
        return None

    return data


def gps_to_enu(lat: np.ndarray, lon: np.ndarray,
               ref_lat: float, ref_lon: float) -> Tuple[np.ndarray, np.ndarray]:
    """Convert GPS lat/lon to local ENU (East-North) coordinates in meters.

    Uses a simple equirectangular projection — sufficient for distances < 50km.
    The reference point becomes (0, 0) in ENU.

    Args:
        lat: Latitude array in degrees
        lon: Longitude array in degrees
        ref_lat: Reference latitude in degrees (session origin)
        ref_lon: Reference longitude in degrees (session origin)

    Returns:
        (east_m, north_m): ENU coordinates in meters
    """
    R = 6371000.0  # Earth radius in meters

    lat_rad = np.radians(lat)
    lon_rad = np.radians(lon)
    ref_lat_rad = np.radians(ref_lat)
    ref_lon_rad = np.radians(ref_lon)

    east = R * (lon_rad - ref_lon_rad) * np.cos(ref_lat_rad)
    north = R * (lat_rad - ref_lat_rad)

    return east, north


if __name__ == '__main__':
    import sys

    # Quick test: load and inspect a dataset file
    if len(sys.argv) > 1:
        filepath = sys.argv[1]
    else:
        # Try to find any CSV in the default dataset location
        default_paths = [
            os.path.join(os.path.dirname(__file__), '..', 'io-vnbd'),
            os.path.join(os.path.dirname(__file__), '..', 'IO-VNBD'),
        ]
        filepath = None
        for root in default_paths:
            if os.path.exists(root):
                csvs = find_csv_files(root)
                if csvs:
                    filepath = csvs[0]
                    break

        if filepath is None:
            print("Usage: python iovnbd_loader.py <path_to_csv>")
            print("\nOr place the IO-VNBD dataset in data/io-vnbd/")
            print("Download from: https://github.com/onyekpeu/IO-VNBD")
            sys.exit(1)

    data = load_sequence(filepath)
    if data is not None:
        print("\n--- Data Summary ---")
        print(f"Timestamps: {data['timestamp_s'][0]:.2f}s to {data['timestamp_s'][-1]:.2f}s")
        print(f"Accel range: {np.nanmin(data['accel']):.2f} to {np.nanmax(data['accel']):.2f} m/s²")
        if not np.all(np.isnan(data['gyro'])):
            print(f"Gyro range: {np.nanmin(data['gyro']):.4f} to {np.nanmax(data['gyro']):.4f} rad/s")
        if not np.all(np.isnan(data['gps_lat'])):
            valid = ~np.isnan(data['gps_lat'])
            print(f"GPS coverage: {np.sum(valid)}/{len(valid)} samples")
            print(f"GPS lat: {np.nanmin(data['gps_lat']):.6f} to {np.nanmax(data['gps_lat']):.6f}")
            print(f"GPS lon: {np.nanmin(data['gps_lon']):.6f} to {np.nanmax(data['gps_lon']):.6f}")
