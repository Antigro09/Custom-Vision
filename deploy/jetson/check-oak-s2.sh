#!/usr/bin/env bash
# Give the optical check exclusive USB access, then return the camera to the service.
set -euo pipefail
cd "$(dirname "$0")/../.."
export PYTHONPATH=/opt/1086-world/vendor:$PWD/vendor-oak
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
python=$HOME/Documents/Custom-Vision/.venv/bin/python
[[ -x "$python" && $EUID -ne 0 ]] || { echo 'Run as the Jetson vision user.' >&2; exit 2; }
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    exec "$python" -m scripts.check_oak_s2 --help
fi
if ! lsusb -d 03e7: >/dev/null; then
    echo 'No Luxonis USB device. Check the SuperSpeed port and cable. No service changed.' >&2
    exit 1
fi
unit=custom-vision.service
if systemctl is-active --quiet "$unit"; then
    if [[ $(systemctl show -p WorkingDirectory --value "$unit") != "$PWD" ]]; then
        echo 'A different vision profile is running. Left it alone.' >&2
        exit 1
    fi
    sudo -v
    trap 'sudo systemctl start "$unit" && systemctl is-active "$unit" >&2 || { echo "Check vision service restart." >&2; exit 1; }' EXIT
    sudo systemctl stop "$unit"
fi
"$python" -m scripts.check_oak_s2 "$@"
