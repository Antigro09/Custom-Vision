#!/bin/bash
# Operate inside a fresh extracted directory. No package installs, system or service changes.
set -euo pipefail
cd "$(dirname "$0")/../.."
py="${JETSON_PYTHON:-../Custom-Vision/.venv/bin/python}"
if [[ ! -x "$py" ]]; then py="${JETSON_PYTHON:-.venv/bin/python}"; fi
[[ -x "$py" ]] || { echo 'Set JETSON_PYTHON to your existing JetPack-compatible Python.' >&2; exit 2; }
export PYTHONPATH="$PWD" JETSON_PYTHON="$py"
if [[ -d build/nt-python ]]; then export PYTHONPATH="$PWD:$PWD/build/nt-python"; fi
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
base=models/fuel-512/best
case "${1:-check}" in
  verify) sha256sum -c --quiet SHA256SUMS ;;
  nt-local)
    # Link only the three matching NT packages. The rest of the user site
    # could shadow the JetPack builds of NumPy, OpenCV or TensorRT.
    "$py" - <<'PY'
from importlib.metadata import distributions
from pathlib import Path
import site
root = Path(site.getusersitepackages())
names = ("pyntcore", "robotpy-wpinet", "robotpy-wpiutil")
versions = {d.name.lower().replace("_", "-"): d.version for d in distributions(path=[root]) if d.name}
if any(name not in versions for name in names) or len({versions[n] for n in names}) != 1:
    raise SystemExit("Install matching NTCore, WPINet and WPIUtil packages first")
target = Path("build/nt-python")
target.mkdir(parents=True, exist_ok=True)
packages = ["ntcore", "wpinet", "wpiutil"]
packages.extend(name.replace("-", "_") + "-" + versions[name] + ".dist-info" for name in names)
for name in packages:
    if not (root / name).is_dir():
        raise SystemExit("Missing user package " + name)
    if (target / name).exists() and (target / name).resolve() != (root / name).resolve():
        raise SystemExit("Refusing to overwrite " + name)
for name in packages:
    if not (target / name).exists():
        (target / name).symlink_to(root / name, target_is_directory=True)
PY
    PYTHONPATH="$PWD:$PWD/build/nt-python" "$py" -c 'import ntcore, wpinet, wpiutil'
    ;;
  check)
    "$py" -m custom_vision.app --config config/jetson-track.yaml --check
    "$py" - <<'PY'
import cv2, numpy, ntcore, platform, sys
from custom_vision.nt_clock import NtClockAdapter
print(platform.machine(),sys.version.split()[0],"OpenCV",cv2.__version__,"NumPy",numpy.__version__)
print("Supported NT clock:",NtClockAdapter(ntcore).supported)
for name in ("tensorrt","vpi"):
    try:
        mod=__import__(name)
        print(name,getattr(mod,"__version__","installed"))
    except ImportError:
        print(name,"not installed")
PY
    ;;
  java) "$py" -m custom_vision.season "${2:-config/jetson-track.yaml}" ;;
  java-class) "$py" -m custom_vision.season --class-file "${2:-config/jetson-track.yaml}" ;;
  inspect) "$py" -m custom_vision.stereo_setup inspect ;;
  engine)
    sha256sum -c --quiet SHA256SUMS
    [[ $(uname -m) == aarch64 && -f /etc/nv_tegra_release ]] || { echo 'Build on the Jetson.' >&2; exit 2; }
    [[ ! -e "$base.engine" && ! -e "$base.engine.sha256" ]] || { echo 'Use a new bundle for each build.' >&2; exit 2; }
    "$py" -c 'import tensorrt as trt; assert trt.__version__.split(".")[0]=="10", "Check TensorRT version"'
    tmpdir=$(mktemp -d models/fuel-512/.build.XXXXXX)
    trap 'rm -f -- "$tmpdir/candidate.engine"; rmdir -- "$tmpdir"' EXIT
    bash scripts/build_engine.sh "$base.onnx" "$tmpdir/candidate.engine"
    "$py" scripts/evaluate_fuel.py --model "$base.onnx" --data data/public-fuel \
        --engine "$tmpdir/candidate.engine" --report "$base.trt.json"
    "$py" deploy/jetson/parity.py "$base.evaluation.json" "$base.trt.json"
    mv "$tmpdir/candidate.engine" "$base.engine"
    sha256sum "$base.engine" > "$base.engine.sha256"
    "$py" -m custom_vision.app --config config/jetson-track-trt.yaml --check
    ;;
  prepare-camera|prepare-brio)
    [[ -f "${2:-}" ]] || { echo "Specify a local bench profile." >&2; exit 2; }
    mkdir -p build
    if grep -Eq 'optimized_pupil:[[:space:]]+true' "$2" &&
       [[ ! -e build/pupil/libapriltag.so || scripts/build_pupil.sh -nt build/pupil/libapriltag.so ||
          scripts/optimize_pupil.py -nt build/pupil/libapriltag.so ||
          native/recover_tag36h11.h -nt build/pupil/libapriltag.so ||
          native/tag_workers.c -nt build/pupil/libapriltag.so ]]; then
        ./scripts/build_pupil.sh
    fi
    if grep -Eq 'native_mjpeg:[[:space:]]+true' "$2"; then
        mjpeg="custom_vision/_mjpeg_decode$("$py" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')"
        if [[ ! -e "$mjpeg" || native/mjpeg_decode.cpp -nt "$mjpeg" || scripts/build_mjpeg_decode.sh -nt "$mjpeg" ]]; then
            ./scripts/build_mjpeg_decode.sh || echo 'Optional JPEG decoder build failed. Check libjpeg-turbo headers.' >&2
        fi
    fi
    if grep -Eq 'batch_pose:[[:space:]]+true' "$2"; then
        batch="custom_vision/_pose_batch$("$py" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')"
        if [[ ! -e "$batch" || native/cpu_tag_pose.hpp -nt "$batch" ||
              native/pose_batch.cpp -nt "$batch" || scripts/build_pose_batch.sh -nt "$batch" ]]; then
            ./scripts/build_pose_batch.sh
        fi
    fi
    if grep -Eq 'backend:[[:space:]]+tensorrt' "$2"; then
        decode="custom_vision/_fuel_decode$("$py" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')"
        if [[ ! -e "$decode" || ! -s build/fuel_decode.sources ]] ||
           ! sha256sum -c --quiet build/fuel_decode.sources; then
            ./scripts/build_fuel_decode.sh
        fi
    fi
    if grep -Eq 'cuda_preprocess:[[:space:]]+true' "$2"; then
        # Release archives use normalized mtimes. Rebuild an older installed
        # kernel even if its binary is newer than the extracted source.
        if [[ ! -e build/cuda_preprocess.so || ! -s build/cuda_preprocess.sources ]] ||
           ! sha256sum -c --quiet build/cuda_preprocess.sources; then
            ./scripts/build_cuda_preprocess.sh
        fi
    fi
    ;;
  brio)
    # Keep the checksummed template untouched when the dashboard saves live edits.
    test -e config/brio-local.yaml || cp config/jetson-brio.yaml config/brio-local.yaml
    sha256sum -c "$base.engine.sha256"
    ./deploy/jetson/device.sh prepare-camera config/brio-local.yaml
    exec "$py" -m custom_vision.app --no-nt --config config/brio-local.yaml ;;
  profile)
    shift
    "$py" -m custom_vision.profile_camera "$@" ;;
  view)
    [[ $# -eq 2 ]] || { echo 'Supply your pixel-only local config.' >&2; exit 2; }
    "$py" - "$2" <<'PY'
import sys
from custom_vision.config import load_config
cfg=load_config(sys.argv[1])
if cfg.get("device_role")!="jetson_objects" or cfg["dashboard"]["host"]!="127.0.0.1" or any(
    p.get("pickup",{}).get("mode")!="pixels" for p in cfg["pipelines"]):
    raise SystemExit("Use one pixel-only Jetson profile bound to loopback")
PY
    "$py" -m custom_vision.app --no-nt --config "$2" ;;
  *) echo 'Use verify, nt-local, prepare-camera, check, inspect, java, java-class, engine, brio, profile or view' >&2; exit 2 ;;
esac
