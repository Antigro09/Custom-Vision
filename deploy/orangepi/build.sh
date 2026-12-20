#!/bin/bash
# Build and inspect a board-specific raw disk image in disposable Linux ARM64 containers.
# No physical drive, device, privileged container or host mount beyond this project.
set -euo pipefail
cd "$(dirname "$0")/../.."
work=$PWD/build/orangepi
recipe=$PWD/deploy/orangepi
mkdir -p "$work/base" "$work/empty"
if [[ -n "$(ls -A "$work/empty")" ]]; then echo 'Expected empty Docker context' >&2; exit 1; fi
docker info >/dev/null
base=Armbian_26.11.3_Orangepi5_trixie_vendor_6.1.172_minimal.img.xz
url=https://dl.armbian.com/orangepi5/archive
fetch() {
  if [[ ! -s "$2" ]]; then
    curl -q -fsSL --proto '=https' --proto-redir '=https' --retry 3 -o "$2.partial" "$1"
    mv "$2.partial" "$2"
  fi
}
fetch "$url/$base" "$work/base/$base"
fetch "$url/$base.asc" "$work/base/$base.asc"
fetch 'https://keyserver.ubuntu.com/pks/lookup?op=get&search=0xDF00FAF1C577104B50BF1D0093D6889F9F0E78D5' "$work/base/image-key.gpg"
bash "$recipe/pair.sh"

docker build --platform linux/arm64 -t cv1086-sd-builder:local -f "$recipe/Builder.Dockerfile" "$work/empty"
docker build --platform linux/arm64 -t cv1086-runtime:local -f "$recipe/Runtime.Dockerfile" "$work/empty"
stage=$(mktemp -d "$work/stage.XXXXXX")
network=''
cleanup() {
  if [[ -n "$network" ]]; then docker network rm "$network" >/dev/null || true; fi
  if [[ "$stage" == "$work"/stage.* ]]; then rm -rf -- "$stage"; fi
}
trap cleanup EXIT
python3 "$recipe/stage.py" "$stage"
common=(--rm --platform linux/arm64)
runtime=(docker run "${common[@]}" --network none -v "$stage:/src" -w /src
         -e PYTHONPATH=/src -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1
         -v "$work:/out" -v "$recipe:/recipe:ro" cv1086-runtime:local)
"${runtime[@]}" bash /recipe/compile.sh
"${runtime[@]}" python -m pytest -q tests/test_native_apriltags.py tests/test_apriltags.py \
  tests/test_nt_clock.py tests/test_stereo.py tests/test_dashboard_controls.py \
  tests/test_pickup.py tests/test_publisher.py tests/test_fuel_data.py tests/test_season.py \
  tests/test_visual_odometry.py tests/test_benchmark_apriltags.py
"${runtime[@]}" bash /recipe/runtime.sh
# A non-loopback interface is necessary for NT discovery. Keep the test LAN internal.
network=$(docker network create --internal "cv1086-image-$$")
docker run "${common[@]}" --network "$network" -v "$work:/work" -v "$recipe:/recipe:ro" \
  -e CHECK_ONLY="${CHECK_ONLY:-0}" -w /work cv1086-sd-builder:local bash /recipe/prepare.sh
if [[ "${CHECK_ONLY:-0}" != 1 ]]; then
  (cd "$work" && shasum -a 256 -c 1086-tags-orangepi5-arm64.img.xz.sha256)
  echo "$work/1086-tags-orangepi5-arm64.img.xz"
fi
