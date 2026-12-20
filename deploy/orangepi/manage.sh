#!/bin/bash
# Headless operator tools. Host key confirmation is left to OpenSSH.
set -euo pipefail
cd "$(dirname "$0")/../.."
host="${VISION_HOST:-tags1086.local}"
key="${VISION_IDENTITY:-$HOME/.ssh/1086_orangepi5}"
port="${VISION_LOCAL_PORT:-5801}"
case "${1:-dashboard}" in
  help|--help|-h) echo 'manage.sh verify | dashboard | status | pull | ssh | restart | stop | start | cameras | java | java-class'; exit 0;;
esac
test -r "$key" || { echo 'Missing the SSH operator key paired with this image.' >&2; exit 1; }
[[ "$host" =~ ^[a-zA-Z0-9][a-zA-Z0-9.-]*$ && "$port" =~ ^[0-9]{2,5}$ ]] || exit 2
remote="vision@$host"
opts=(-i "$key" -o IdentitiesOnly=yes -o ConnectTimeout=7 -o ServerAliveInterval=10 -o ServerAliveCountMax=3)
case "${1:-dashboard}" in
  verify)
    t=build/orangepi
    (cd "$t" && shasum -a 256 -c 1086-tags-orangepi5-arm64.img.xz.sha256)
    [[ -r "$key.pub" && -r "$t/operator.pub" ]] || { echo 'Missing the paired public key.' >&2; exit 1; }
    cmp -s <(awk 'NR==1 {print $1,$2}' "$key.pub") "$t/operator.pub" || {
      echo "The operator public key differs from the local image build. Rebuild before flashing." >&2
      exit 1
    }
    echo "Image checksum and paired public key match. No device contacted.";;
  dashboard)
    echo "After SSH connects open http://127.0.0.1:$port . Keep this window open. Press Control-C to close the tunnel."
    exec ssh "${opts[@]}" -o ExitOnForwardFailure=yes -N -L "127.0.0.1:$port:127.0.0.1:5801" "$remote";;
  ssh) exec ssh "${opts[@]}" "$remote";;
  status) exec ssh "${opts[@]}" "$remote" 'systemctl status custom-vision.service --no-pager; journalctl -u custom-vision.service --no-pager -n 40';;
  start|stop|restart) exec ssh "${opts[@]}" "$remote" "sudo -n /usr/bin/systemctl $1 custom-vision.service";;
  java) exec ssh "${opts[@]}" "$remote" '/opt/vision/bin/vision -m custom_vision.season config/local.yaml';;
  java-class) exec ssh "${opts[@]}" "$remote" '/opt/vision/bin/vision -m custom_vision.season --class-file config/local.yaml';;
  cameras) exec ssh "${opts[@]}" "$remote" 'LD_LIBRARY_PATH=/opt/vision/lib /opt/vision/bin/v4l2-ctl --list-devices; LD_LIBRARY_PATH=/opt/vision/lib /opt/vision/bin/v4l2-ctl --list-formats-ext';;
  pull)
    umask 077
    mkdir -p data/orangepi
    dest=$(mktemp -d "data/orangepi/$(date -u +%Y%m%dT%H%M%SZ).XXXXXX")
    ssh "${opts[@]}" "$remote" 'cd Custom-Vision && tar -czf - config calibration data packages.json' > "$dest/vision.tar.gz.partial"
    gzip -t "$dest/vision.tar.gz.partial"
    mv "$dest/vision.tar.gz.partial" "$dest/vision.tar.gz"
    ssh "${opts[@]}" "$remote" 'journalctl -u custom-vision.service -n 2000 --no-pager' > "$dest/service.log"
    echo "Saved configuration, camera data and logs under $PWD/$dest";;
  *) echo 'Run manage.sh --help for commands.' >&2; exit 2;;
esac
