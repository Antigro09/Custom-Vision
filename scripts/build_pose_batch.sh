#!/usr/bin/env bash
# Just the OpenCV single-tag solver for Pupil. No tag library download.
set -euo pipefail
cd "$(dirname "$0")/.."
py="${JETSON_PYTHON:-.venv/bin/python}"
ext=$("$py" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
mkdir -p build
temp=$(mktemp -d build/pose-batch.XXXXXX)
trap 'rm -rf "$temp"' EXIT
read -r -a includes <<< "$("$py" -m pybind11 --includes)"
read -r -a opencv <<< "$(pkg-config --cflags --libs-only-L opencv4)"
compiler_flags=(-std=c++17 -O3 -fPIC -fvisibility=hidden -shared)
if [[ "$(uname -s)" == Darwin ]]; then compiler_flags+=(-undefined dynamic_lookup); fi
"${CXX:-c++}" "${compiler_flags[@]}" "${includes[@]}" "${opencv[@]}" \
  native/pose_batch.cpp -lopencv_calib3d -lopencv_core -o "$temp/_pose_batch$ext"
mv "$temp/_pose_batch$ext" "custom_vision/_pose_batch$ext"
