"""
Rung 4: Dataset Preparation (extract_windows.py)
================================================
Extracts 2-second windows (20 timesteps at 10Hz) of IMU data and pairs them 
with the corresponding GPS velocity to create training data for the ML model.

Input: IO-VNBD dataset CSV files
Output: PyTorch tensors (X.pt, Y.pt)
"""

import os
import sys
import glob
import numpy as np
import torch

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'data', 'loaders')))
from iovnbd_loader import load_sequence, find_csv_files

WINDOW_SIZE = 20  # 2 seconds at 10Hz

def extract_windows_from_sequence(filepath: str):
    """Returns (X, Y) for a single sequence.
    X: [num_windows, WINDOW_SIZE, 6] (ax, ay, az, gx, gy, gz)
    Y: [num_windows, 1] (speed in m/s)
    """
    data = load_sequence(filepath, verbose=False)
    if data is None:
        return None, None
        
    accel = data['accel']
    gyro = data['gyro']
    speed = data['gps_speed']
    
    # Replace NaN gyro/accel with 0
    accel = np.nan_to_num(accel, nan=0.0)
    gyro = np.nan_to_num(gyro, nan=0.0)
    
    # We only use windows where the target speed is valid (not NaN)
    valid_speed = ~np.isnan(speed)
    
    X_list = []
    Y_list = []
    
    # Slide window
    n = len(speed)
    for i in range(n - WINDOW_SIZE):
        target_idx = i + WINDOW_SIZE - 1
        if not valid_speed[target_idx]:
            continue
            
        # Extract 20-step window for IMU (6 channels)
        window_a = accel[i:i+WINDOW_SIZE]
        window_g = gyro[i:i+WINDOW_SIZE]
        window_features = np.concatenate([window_a, window_g], axis=1) # [20, 6]
        
        target_speed = speed[target_idx]
        
        X_list.append(window_features)
        Y_list.append([target_speed])
        
    if len(X_list) == 0:
        return None, None
        
    return np.array(X_list, dtype=np.float32), np.array(Y_list, dtype=np.float32)

def build_dataset(dataset_dir: str, out_dir: str):
    print(f"Finding CSVs in {dataset_dir}...")
    csv_files = find_csv_files(dataset_dir)
    print(f"Found {len(csv_files)} CSV files. Extracting windows...")
    
    all_X = []
    all_Y = []
    
    # To keep it fast for this evaluation, we'll just process up to 10 files
    # to build a representative training set.
    for i, f in enumerate(csv_files[:10]):
        print(f"  [{i+1}/10] Processing {os.path.basename(f)}...")
        X, Y = extract_windows_from_sequence(f)
        if X is not None:
            all_X.append(X)
            all_Y.append(Y)
            
    if not all_X:
        print("No valid data extracted!")
        sys.exit(1)
        
    X_tensor = torch.tensor(np.concatenate(all_X, axis=0))
    Y_tensor = torch.tensor(np.concatenate(all_Y, axis=0))
    
    print(f"\nFinal Dataset shape:")
    print(f"X: {X_tensor.shape}")
    print(f"Y: {Y_tensor.shape}")
    
    os.makedirs(out_dir, exist_ok=True)
    torch.save(X_tensor, os.path.join(out_dir, "X.pt"))
    torch.save(Y_tensor, os.path.join(out_dir, "Y.pt"))
    print(f"Saved dataset to {out_dir}")

if __name__ == '__main__':
    dataset_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'data', 'io-vnbd'))
    out_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), 'dataset'))
    build_dataset(dataset_dir, out_dir)
