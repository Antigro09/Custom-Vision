#!/usr/bin/env bash
# Keep standard FP32 rounding. Fast math changes threshold and overlap ties.
set -euo pipefail
cd "$(dirname "$0")/.."
py="${JETSON_PYTHON:-.venv/bin/python}"
ext=$("$py" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
mkdir -p build
temp=$(mktemp -d build/decode.XXXXXX)
trap 'rm -rf "$temp"' EXIT
read -r -a includes <<< "$("$py" -m pybind11 --includes)"
flags=(-std=c++17 -O3 -ffp-contract=off -fno-fast-math -fPIC -fvisibility=hidden -shared)
if [[ "$(uname -s)" == Darwin ]]; then flags+=(-undefined dynamic_lookup); fi
"${CXX:-c++}" "${flags[@]}" "${includes[@]}" native/fuel_decode.cpp -o "$temp/_fuel_decode$ext"
mv "$temp/_fuel_decode$ext" "custom_vision/_fuel_decode$ext"
if command -v sha256sum >/dev/null; then
    sha256sum native/fuel_decode.cpp scripts/build_fuel_decode.sh > "$temp/fuel_decode.sources"
    mv "$temp/fuel_decode.sources" build/fuel_decode.sources
fi
