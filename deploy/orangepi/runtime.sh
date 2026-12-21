#!/bin/bash
# Assemble the ARM64 payload in a Linux container. Never copy a host virtualenv or user data.
set -euo pipefail
export LC_ALL=C
cd /src
base=/tmp/payload
venv=$base/opt/vision
app=$base/home/vision/Custom-Vision
lib=$venv/lib/python3.12
mkdir -p "$app"/{config,data,calibration,scripts} "$lib/site-packages" "$venv/bin" "$venv/licenses"
cp -L /usr/local/bin/python3.12 "$venv/bin/python3"
cp -L /usr/local/lib/libpython3.12.so.1.0 "$venv/lib/"
cp -L /usr/bin/v4l2-ctl "$venv/bin/"
cp /apriltag/LICENSE.md "$venv/licenses/apriltag.md"
rsync -aL --exclude='__pycache__' --exclude='site-packages' --exclude='*/test/' \
    --exclude='idlelib' --exclude='tkinter' --exclude='turtledemo' --exclude='ensurepip' \
    /usr/local/lib/python3.12/ "$lib/"
(
  cd /usr/local/lib/python3.12/site-packages
  rsync -aL --exclude='__pycache__' --exclude='tests' --exclude='include' --exclude='*.pyi' \
    _yaml yaml PyYAML-* cv2 opencv_contrib_python_headless* pupil_apriltags* numpy* \
    native ntcore wpinet wpiutil robotpy_* pyntcore-* "$lib/site-packages/"
)
rsync -a --exclude='__pycache__' --exclude='.DS_Store' custom_vision "$app/"
cp scripts/{benchmark_apriltags,benchmark_rk3588,demo_apriltags,compare_tag_profiles}.py "$app/scripts/"
# The OS provides libc and the loader. Ship the direct and transitive library closure for
# the C++ core, Python modules and v4l2-ctl under a process-local library path.
find "$app" "$venv" -type f \( -name '*.so*' -o -name python3 -o -name v4l2-ctl \) -print0 |
  xargs -0 -n 40 ldd 2>/dev/null | awk '$2=="=>" && $3 ~ /^\/(usr\/)?lib\// { print $3 }' |
  sort -u | while read -r dep; do
    case "${dep##*/}" in
      libc.so.*|libm.so.*|libresolv.so.*|librt.so.*|libdl.so.*|libpthread.so.*|ld-linux-*) continue ;;
    esac
    cp -L "$dep" "$venv/lib/"
    pkg=$(dpkg-query -S "$(realpath "$dep")" 2>/dev/null | head -1 | cut -d: -f1 || :)
    if test -n "$pkg" && test -f "/usr/share/doc/$pkg/copyright"; then
      cp -L "/usr/share/doc/$pkg/copyright" "$venv/licenses/$pkg.txt"
    fi
  done
python - <<'PY'
from pathlib import Path
import yaml, json, importlib.metadata as meta
dest = Path("/tmp/payload/home/vision/Custom-Vision")
(dest/"config"/"orange-pi-tags.yaml").write_bytes(Path("config/orange-pi-tags.yaml").read_bytes())
(dest/"config"/"four-camera-template.yaml").write_bytes(Path("config/orange-pi-four.yaml").read_bytes())
cfg = yaml.safe_load(Path("config/orange-pi-tags.yaml").read_text())
cfg["networktables"]["enabled"] = True
cfg["dashboard"].update(enabled=True, host="127.0.0.1", stream_fps=8, stream_width=640, jpeg_quality=68)
(dest/"config"/"local.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
(dest/"config"/"factory.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
packages = {p.name:p.version for p in meta.distributions(path=["/tmp/payload/opt/vision/lib/python3.12/site-packages"])}
(dest/"packages.json").write_text(json.dumps(packages,sort_keys=True,indent=2)+"\n")
PY
cat > "$venv/bin/vision" <<'SCRIPT'
#!/bin/sh
set -eu
cd /home/vision/Custom-Vision
export PYTHONHOME=/opt/vision PYTHONPATH=/home/vision/Custom-Vision
export LD_LIBRARY_PATH=/opt/vision/lib PATH=/opt/vision/bin:/usr/bin:/bin
export PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MALLOC_ARENA_MAX=2
if test "$#" -eq 0; then set -- -m custom_vision.app --config config/local.yaml; fi
exec /opt/vision/bin/python3 "$@"
SCRIPT
chmod 755 "$venv/bin/vision"
cd "$base"
find . -type f -print0 | sort -z | xargs -0 sha256sum > /out/payload.sha256
tar -cf /out/payload.tar opt home
du -sh "$venv" "$app"
