#!/usr/bin/env bash
# Activate a staged copy of the private Jetson V8 install. Never replace the
# live webcam tree, NVIDIA Python environment, robot program or motion service.
set -euo pipefail
cd "$(dirname "$0")/../.."
user=$(id -un)
[[ $user =~ ^[a-z_][a-z0-9_-]*$ && $HOME == "/home/$user" && $EUID -ne 0 ]] || {
    echo 'Run as the Jetson service user.' >&2; exit 2;
}
[[ $(systemctl show -p User --value custom-vision.service) == "$user" ]]
dest=/etc/systemd/system/custom-vision.service.d
unit=$dest/40-1086-oak.conf
rule=/etc/udev/rules.d/80-1086-oak.rules
tmp=$(mktemp -d)
trap 'rm -f "$tmp/profile.conf"; rmdir "$tmp"' EXIT
sed "s/@USER@/$user/g" deploy/jetson/v8-oak-s2.conf.in > "$tmp/profile.conf"
for file in "$unit" "$rule"; do
    [[ $file == "$unit" ]] && expected=$tmp/profile.conf || expected=deploy/jetson/80-1086-oak.rules
    if [[ -L $file ]] || { [[ -e $file ]] && ! cmp -s "$file" "$expected"; }; then
        echo "Refusing to replace an unrelated file at $file" >&2
        exit 1
    fi
done

rollback() {
    sudo rm -f -- "$unit" "$rule"
    sudo udevadm control --reload-rules
    sudo systemctl daemon-reload
    sudo systemctl restart custom-vision.service
    systemctl is-active custom-vision.service
}
case ${1:-} in
    rollback) [[ -e $unit ]] || exit 0; rollback; exit 0 ;;
    check|activate) ;;
    *) echo 'Usage: activate-oak-s2.sh check|activate|rollback' >&2; exit 2 ;;
esac
[[ $PWD == "$HOME/Documents/Custom-Vision-v8-oak-s2" ]]
python=$HOME/Documents/Custom-Vision/.venv/bin/python
export PYTHONPATH=/opt/1086-world/vendor:$PWD/vendor-oak
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
"$python" -c 'import depthai; assert depthai.__version__=="3.13.0"; print("DepthAI", depthai.__version__)'
"$python" -m custom_vision.app --config config/v8-oak-d-s2.yaml --check
[[ $1 == activate ]] || exit 0
# The base unit supplies CPU affinity, GPU floor, supplementary groups and restart policy.
sudo -v
sudo install -m 0644 deploy/jetson/80-1086-oak.rules "$rule"
sudo udevadm control --reload-rules
sudo mkdir -p "$dest"
sudo install -m 0644 "$tmp/profile.conf" "$unit"
sudo systemctl daemon-reload
if sudo systemctl restart custom-vision.service && "$python" - <<'PY'
import json, time, urllib.request
def get(path):
    with urllib.request.urlopen("http://127.0.0.1:5801/api/"+path, timeout=1) as r:
        return json.load(r)
for _ in range(60):
    try:
        p = get("config")["config"]["pipelines"][0]
        s = get("status")["intake_objects"]
        if (p["camera"]["backend"] == "depthai" and s["backend"] == "tensorrt"
                and s["detector_device"] == "cuda" and
                ((s["connected"] and s.get("oak")) or
                 (s.get("error") or "").startswith("Waiting for OAK-D S2"))):
            print("OAK profile loaded.", s.get("error") or "Live synchronized stream.")
            break
    except (OSError, KeyError, ValueError):
        pass
    time.sleep(.5)
else:
    raise SystemExit("OAK camera or runtime failed validation")
PY
then
    systemctl is-active custom-vision.service
else
    echo 'Restoring the original webcam service.' >&2
    rollback
    exit 1
fi
