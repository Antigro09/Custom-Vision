#!/bin/bash
set -euo pipefail
cd /src
cp -R /apriltag /tmp/pi-tags
python scripts/optimize_orangepi.py /tmp/pi-tags
cmake -S . -B /tmp/native -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DPython_EXECUTABLE=/usr/local/bin/python -Dpybind11_DIR="$(python -m pybind11 --cmakedir)" \
  -DCUSTOM_VISION_CUDA_PREPROCESS=OFF -DCUSTOM_VISION_CUDA_APRILTAGS=OFF \
  -DCUSTOM_VISION_CUDA_POSE=OFF -DCUSTOM_VISION_NATIVE_CPU=OFF \
  -DCMAKE_C_FLAGS_RELEASE="-O3 -DNDEBUG -mtune=cortex-a76" \
  -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -mtune=cortex-a76" \
  -DFETCHCONTENT_SOURCE_DIR_VISION_APRILTAG=/tmp/pi-tags
cmake --build /tmp/native --parallel 3
python -m custom_vision.app --check --config config/orange-pi-tags.yaml
python -c 'from custom_vision._native import capabilities; print(capabilities())'
