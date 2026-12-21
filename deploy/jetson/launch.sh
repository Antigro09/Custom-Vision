#!/bin/bash
set -eu
cd "$(dirname "$0")"
export PYTHONPATH="$PWD" PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
py="$HOME/Documents/Custom-Vision/.venv/bin/python"
if [[ -f build/desktop-python ]]; then read -r py < build/desktop-python; fi
py="${JETSON_PYTHON:-$py}"
export JETSON_PYTHON="$py"
if [[ -d build/nt-python ]]; then export PYTHONPATH="$PWD:$PWD/build/nt-python"; fi
mode=${1:-both}
case "$mode" in
 tags|mono-720|mono-800) ;;
 dual) [[ -f config/dual-trt.yaml ]] || { echo 'Set up the second camera with camera_profiles.py --second-camera first.'; exit 2; }
 sha256sum -c models/fuel-512/best.engine.sha256
 mode=dual-trt ;;
 color-720|color-800) sha256sum -c models/fuel-512/best.engine.sha256 ;;
 both|fuel)
 if [[ -e models/fuel-512/best.engine || -e models/fuel-512/best.engine.sha256 ]]; then
 sha256sum -c models/fuel-512/best.engine.sha256
 mode=$mode-trt
 else
 echo 'TensorRT unavailable. Using yellow color filtering only.'
 mode=$mode-color
 fi ;;
 *) exit 2 ;;
esac
echo "1086 Vision • $mode • Ctrl+C to stop or switch modes"
url=http://127.0.0.1:5801
if curl -fsS --max-time 2 "$url" >/dev/null 2>&1; then
 echo 'Dashboard port in use. Close the existing session first.'; sleep 6; exit 1
fi
if [[ ! -e "config/$mode.yaml" ]]; then "$py" deploy/jetson/camera_profiles.py; fi
./deploy/jetson/device.sh prepare-camera "config/$mode.yaml"
if [[ -n "${DISPLAY:-}" ]]; then
 (for i in {1..120}; do sleep 1; if curl -fsS --max-time 1 "$url" >/dev/null 2>&1; then /snap/bin/chromium "$url"; break; fi; done) &
fi
exec "$py" -m custom_vision.app --no-nt --config "config/$mode.yaml"
