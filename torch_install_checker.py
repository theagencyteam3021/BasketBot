# run this file to check how applicable your PC/install if for testing
# should say something like:
# True
# PyTorch version: 2.14.1+cu132
# PyTorch CUDA build: 13.2
# NVIDIA Driver: OK

import torch
import subprocess

print(torch.cuda.is_available())
print(f"PyTorch version: {torch.__version__}")
print(f"PyTorch CUDA build: {torch.version.cuda}")

try:
    result = subprocess.run(['nvidia-smi'], capture_output=True, text=True)
    print("NVIDIA Driver: OK" if result.returncode == 0 else "NVIDIA Driver: Error running nvidia-smi")
except FileNotFoundError:
    print("NVIDIA Driver: NOT FOUND (Are drivers installed?)")
