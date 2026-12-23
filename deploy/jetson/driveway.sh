#!/usr/bin/env bash
# Temporary session only. No changes to either robot service.
set -euo pipefail
umask 077
here=$(cd "$(dirname "$0")" && pwd)
cd "$HOME/Documents/Custom-Vision-v8-oak-s2"
export PYTHONPATH="$PWD:/opt/1086-world/vendor:$PWD/vendor-oak"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /opt/vision/bin/start "$HOME/Documents/Custom-Vision/.venv/bin/python" "$here/driveway.py" "$@"
