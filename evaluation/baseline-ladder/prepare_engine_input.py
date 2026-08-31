"""
Preprocessor: Convert IO-VNBD AndroSensor CSVs into a standardized format
that the Kotlin EngineRunner can consume.

Input:  Raw AndroSensor CSV (varying column names)
Output: Standardized CSV with columns: timestamp_s,ax,ay,az,gx,gy,gz
"""

import os
import sys
import numpy as np

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'data', 'loaders')))
from iovnbd_loader import load_sequence


import os
import sys
import numpy as np

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'data', 'loaders')))
from iovnbd_loader import load_sequence, gps_to_enu


def convert_to_engine_csv(input_csv: str, output_csv: str):
    """Convert an IO-VNBD CSV into the standardized format for EngineRunner."""
    data = load_sequence(input_csv, verbose=True)
    if data is None:
        print(f"ERROR: Could not load {input_csv}")
        return False

    ts = data['timestamp_s']
    accel = data['accel']
    gyro = data['gyro']
    lat = data['gps_lat']
    lon = data['gps_lon']

    # We assume a fixed accuracy of 5.0m for valid GPS fixes since the dataset lacks an accuracy column
    acc = np.full_like(lat, 5.0)

    # Replace NaN gyro with zeros (some files may lack gyro)
    gyro = np.nan_to_num(gyro, nan=0.0)
    accel = np.nan_to_num(accel, nan=0.0)
    
    # Calculate ENU for GPS
    valid_gps = ~np.isnan(lat)
    if not np.any(valid_gps):
        print("ERROR: No valid GPS data in sequence.")
        return False
        
    first_valid = np.argmax(valid_gps)
    ref_lat, ref_lon = lat[first_valid], lon[first_valid]
    
    east_all = np.full_like(lat, np.nan)
    north_all = np.full_like(lat, np.nan)
    
    east_valid, north_valid = gps_to_enu(lat[valid_gps], lon[valid_gps], ref_lat, ref_lon)
    east_all[valid_gps] = east_valid
    north_all[valid_gps] = north_valid

    os.makedirs(os.path.dirname(output_csv), exist_ok=True)

    with open(output_csv, 'w') as f:
        f.write("timestamp_s,ax,ay,az,gx,gy,gz,gps_east,gps_north,gps_acc\n")
        for i in range(len(ts)):
            # Replace NaNs in GPS with empty strings or large values for Kotlin to parse as null
            e_val = f"{east_all[i]:.6f}" if not np.isnan(east_all[i]) else ""
            n_val = f"{north_all[i]:.6f}" if not np.isnan(north_all[i]) else ""
            a_val = f"{acc[i]:.2f}" if not np.isnan(acc[i]) else ""
            
            f.write(f"{ts[i]:.4f},{accel[i,0]:.6f},{accel[i,1]:.6f},{accel[i,2]:.6f},"
                    f"{gyro[i,0]:.6f},{gyro[i,1]:.6f},{gyro[i,2]:.6f},"
                    f"{e_val},{n_val},{a_val}\n")

    print(f"Wrote {len(ts)} samples to {output_csv}")
    return True


if __name__ == '__main__':
    if len(sys.argv) < 3:
        print("Usage: python prepare_engine_input.py <input_csv> <output_csv>")
        sys.exit(1)

    success = convert_to_engine_csv(sys.argv[1], sys.argv[2])
    if not success:
        sys.exit(1)
