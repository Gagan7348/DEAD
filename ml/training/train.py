"""
Rung 4: PyTorch Training Loop (train.py)
========================================
Trains the VelocityCNN on the extracted IMU windows.
"""

import os
import sys
import torch
import torch.nn as nn
import torch.optim as optim
from torch.utils.data import TensorDataset, DataLoader

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))
from ml.models.VelocityCNN import VelocityCNN

def train_model(dataset_dir: str, epochs: int = 5, batch_size: int = 64):
    print("Loading dataset...")
    X_path = os.path.join(dataset_dir, 'X.pt')
    Y_path = os.path.join(dataset_dir, 'Y.pt')
    
    if not os.path.exists(X_path) or not os.path.exists(Y_path):
        print("Dataset not found. Run extract_windows.py first.")
        sys.exit(1)
        
    X = torch.load(X_path)
    Y = torch.load(Y_path)
    
    print(f"Loaded {len(X)} samples.")
    
    # Simple train/val split (80/20)
    split_idx = int(len(X) * 0.8)
    X_train, Y_train = X[:split_idx], Y[:split_idx]
    X_val, Y_val = X[split_idx:], Y[split_idx:]
    
    train_dataset = TensorDataset(X_train, Y_train)
    val_dataset = TensorDataset(X_val, Y_val)
    
    train_loader = DataLoader(train_dataset, batch_size=batch_size, shuffle=True)
    val_loader = DataLoader(val_dataset, batch_size=batch_size, shuffle=False)
    
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    print(f"Using device: {device}")
    
    model = VelocityCNN().to(device)
    criterion = nn.MSELoss()
    optimizer = optim.Adam(model.parameters(), lr=0.001)
    
    print("Starting training...")
    for epoch in range(epochs):
        model.train()
        train_loss = 0.0
        for batch_X, batch_Y in train_loader:
            batch_X, batch_Y = batch_X.to(device), batch_Y.to(device)
            
            optimizer.zero_grad()
            outputs = model(batch_X)
            loss = criterion(outputs, batch_Y)
            loss.backward()
            optimizer.step()
            
            train_loss += loss.item() * batch_X.size(0)
            
        train_loss /= len(train_loader.dataset)
        
        # Validation
        model.eval()
        val_loss = 0.0
        with torch.no_grad():
            for batch_X, batch_Y in val_loader:
                batch_X, batch_Y = batch_X.to(device), batch_Y.to(device)
                outputs = model(batch_X)
                loss = criterion(outputs, batch_Y)
                val_loss += loss.item() * batch_X.size(0)
                
        val_loss /= len(val_loader.dataset)
        
        # Print RMSE for human-readable velocity error in m/s
        val_rmse = val_loss ** 0.5
        print(f"Epoch {epoch+1}/{epochs} | Train MSE: {train_loss:.4f} | Val MSE: {val_loss:.4f} | Val RMSE: {val_rmse:.4f} m/s")
        
    # Save the PyTorch model
    models_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'models'))
    os.makedirs(models_dir, exist_ok=True)
    pt_path = os.path.join(models_dir, 'velocity_model.pt')
    torch.save(model.state_dict(), pt_path)
    print(f"\nSaved trained model to {pt_path}")
    
    # Export to ONNX directly
    export_onnx(model, device, models_dir)

def export_onnx(model, device, models_dir):
    """Exports the trained PyTorch model to ONNX format."""
    model.eval()
    
    # Dummy input matching the expected input shape (Batch=1, Seq=20, Channels=6)
    dummy_input = torch.randn(1, 20, 6).to(device)
    
    onnx_path = os.path.join(models_dir, 'velocity_model.onnx')
    
    torch.onnx.export(
        model, 
        dummy_input, 
        onnx_path,
        export_params=True,
        opset_version=14,
        do_constant_folding=True,
        input_names=['imu_window'],
        output_names=['speed'],
        dynamic_axes={'imu_window': {0: 'batch_size'}, 'speed': {0: 'batch_size'}}
    )
    print(f"Exported ONNX model to {onnx_path}")

if __name__ == '__main__':
    dataset_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), 'dataset'))
    train_model(dataset_dir, epochs=10)
