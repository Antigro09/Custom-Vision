#!/bin/bash
set -euo pipefail
cd /src
cmake -S . -B /tmp/native -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DPython_EXECUTABLE=/usr/local/bin/python -Dpybind11_DIR="$(python -m pybind11 --cmakedir)" \
  -DCUSTOM_VISION_CUDA_PREPROCESS=OFF -DCUSTOM_VISION_CUDA_APRILTAGS=OFF \
  -DCUSTOM_VISION_CUDA_POSE=OFF -DCUSTOM_VISION_NATIVE_CPU=OFF \
  -DFETCHCONTENT_SOURCE_DIR_VISION_APRILTAG=/apriltag
cmake --build /tmp/native --parallel 3
python -m custom_vision.app --check --config config/orange-pi-tags.yaml
python -c 'from custom_vision._native import capabilities; print(capabilities())'
