#!/bin/bash
set -eu
cd "$(dirname "$0")"
py="${JETSON_PYTHON:-$HOME/Documents/Custom-Vision/.venv/bin/python}"
[[ -x "$py" ]] || { echo 'Set JETSON_PYTHON to the Jetson virtual environment.' >&2; exit 2; }
export JETSON_PYTHON="$(realpath -s "$py")"
"$py" deploy/jetson/camera_profiles.py
./deploy/jetson/device.sh prepare-camera config/both-trt.yaml
printf '%s\n' "$JETSON_PYTHON" > build/desktop-python
dest="$HOME/.local/share/applications"
desktop="$(xdg-user-dir DESKTOP)"
mkdir -p "$dest"
modes=(both tags fuel)
if [[ -f config/dual-trt.yaml ]]; then modes+=(dual); fi
for mode in "${modes[@]}"; do
 case "$mode" in
 dual) name='Custom Vision • Two cameras' ;;
 both) name='Custom Vision • FUEL + AprilTags' ;;
 tags) name='Custom Vision • AprilTags' ;;
 fuel) name='Custom Vision • FUEL' ;;
 esac
 file="1086-vision-$mode.desktop"
 cat > "$dest/$file" <<ENTRY
[Desktop Entry]
Type=Application
Name=$name
Exec="$PWD/launch.sh" $mode
Icon=camera-web
Terminal=true
Categories=Science;
ENTRY
 if [[ -d "$desktop" && "$desktop" != "$HOME" ]]; then
 install -m 755 "$dest/$file" "$desktop/$file"
 gio set "$desktop/$file" metadata::trusted true || true
 fi
done
