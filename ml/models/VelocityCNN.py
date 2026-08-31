import torch
import torch.nn as nn

class VelocityCNN(nn.Module):
    """
    1D-CNN designed to predict scalar velocity from a window of IMU data.
    Input shape: (Batch, Channels, Window_Size) -> e.g., (B, 6, 20)
    Output shape: (Batch, 1) -> speed in m/s
    """
    def __init__(self, in_channels=6, window_size=20):
        super(VelocityCNN, self).__init__()
        
        self.conv_blocks = nn.Sequential(
            nn.Conv1d(in_channels, 32, kernel_size=3, padding=1),
            nn.ReLU(),
            nn.BatchNorm1d(32),
            nn.MaxPool1d(2), # -> window_size // 2 (10)
            
            nn.Conv1d(32, 64, kernel_size=3, padding=1),
            nn.ReLU(),
            nn.BatchNorm1d(64),
            nn.MaxPool1d(2)  # -> window_size // 4 (5)
        )
        
        # Calculate flattened size
        flat_size = 64 * (window_size // 4)
        
        self.fc_blocks = nn.Sequential(
            nn.Linear(flat_size, 32),
            nn.ReLU(),
            nn.Linear(32, 1) # Output speed
        )

    def forward(self, x):
        # PyTorch Conv1d expects (Batch, Channels, Length)
        # Our dataset has (Batch, Length, Channels), so we must permute
        x = x.permute(0, 2, 1)
        x = self.conv_blocks(x)
        x = x.view(x.size(0), -1) # Flatten
        x = self.fc_blocks(x)
        return x

# Quick test
if __name__ == '__main__':
    model = VelocityCNN()
    dummy_input = torch.randn(8, 20, 6) # Batch=8, Seq=20, Channels=6
    out = model(dummy_input)
    print(f"Input: {dummy_input.shape} -> Output: {out.shape}")
