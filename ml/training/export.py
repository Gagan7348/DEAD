import os
import sys
import torch

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))
from ml.models.VelocityCNN import VelocityCNN

def main():
    models_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'models'))
    pt_path = os.path.join(models_dir, 'velocity_model.pt')
    onnx_path = os.path.join(models_dir, 'velocity_model.onnx')
    
    if not os.path.exists(pt_path):
        print(f"ERROR: {pt_path} not found.")
        sys.exit(1)
        
    device = torch.device('cpu')
    model = VelocityCNN().to(device)
    model.load_state_dict(torch.load(pt_path, map_location=device, weights_only=True))
    model.eval()
    
    dummy_input = torch.randn(1, 20, 6).to(device)
    
    # Export without dynamo since opset 14 is standard enough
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
    print(f"Successfully exported ONNX model to {onnx_path}")

if __name__ == '__main__':
    main()
