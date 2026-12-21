#!/usr/bin/env bash
# Optional for USB cameras using JPEG restart markers. Requires libjpeg-turbo headers.
set -euo pipefail
cd "$(dirname "$0")/.."
py="${JETSON_PYTHON:-.venv/bin/python}"
ext=$("$py" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
mkdir -p build
temp=$(mktemp -d build/mjpeg.XXXXXX)
trap 'rm -rf "$temp"' EXIT
read -r -a includes <<< "$("$py" -m pybind11 --includes)"
flags=(-std=c++17 -O3 -fPIC -fvisibility=hidden -shared)
if [[ "$(uname -s)" == Darwin ]]; then flags+=(-undefined dynamic_lookup); fi
read -r -a jpeg <<< "$(pkg-config --cflags --libs libjpeg 2>/dev/null || echo -ljpeg)"
"${CXX:-c++}" "${flags[@]}" "${includes[@]}" native/mjpeg_decode.cpp "${jpeg[@]}" -o "$temp/_mjpeg_decode$ext"
mv "$temp/_mjpeg_decode$ext" "custom_vision/_mjpeg_decode$ext"
