#!/usr/bin/env bash
set -euo pipefail
art_cost_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# Isolated OpenCV wheel supports NumPy 2; do not alter ROS/system Python.
python3 -m pip install --target "$art_cost_root/runtime" --no-deps 'opencv-python-headless==4.11.0.86'
touch "$art_cost_root/runtime/COLCON_IGNORE"
python3 -c 'import torch; print("PyTorch:", torch.__version__, "CUDA:", torch.cuda.is_available())'
