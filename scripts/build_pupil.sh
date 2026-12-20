#!/usr/bin/env bash
# Build only the private library used by the opt-in optimized Pupil pipeline.
# No change to system libraries, the Python environment or other cameras.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p build/pupil
temp=$(mktemp -d build/pupil-compile.XXXXXX)
trap 'rm -rf "$temp"' EXIT
archive="$temp/pupil.tar.gz"
if [[ -n "${PUPIL_SOURCE_ARCHIVE:-}" ]]; then
    cp "$PUPIL_SOURCE_ARCHIVE" "$archive"
else
    curl --proto '=https' --fail --silent --show-error --location --max-time 120 \
      'https://files.pythonhosted.org/packages/b9/d2/06ec5cd9ad9835ebd7e8f28b2a4c808215fca39e180dc4f95f26b98a45e7/pupil_apriltags-1.0.4.post11.tar.gz' \
      -o "$archive"
fi
echo "18980da3d3a341e94401cac341768dd453c992d9f0e19a9e6dfdd5c326ff46c4  $archive" | sha256sum -c -
tar -xzf "$archive" -C "$temp" --strip-components=1
src="$temp/apriltags-source"
python3 scripts/optimize_pupil.py "$src"
cmake -S "$src" -B "$temp/compiled" -DCMAKE_INSTALL_LIBDIR=lib \
  -DCMAKE_C_FLAGS_RELEASE='-O3 -DNDEBUG -mcpu=native -fno-math-errno -fno-trapping-math -fno-semantic-interposition -flto=2'
cmake --build "$temp/compiled" --parallel 2
cp "$src/LICENSE.md" build/pupil/LICENSE.md
mv "$temp/compiled/lib/libapriltag.so.3.1.0" build/pupil/libapriltag.so
