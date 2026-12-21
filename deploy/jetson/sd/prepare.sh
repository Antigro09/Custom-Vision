#!/bin/bash
set -euo pipefail
cd /work
root=/check/rootfs
dest=$root/opt/vision
cp /recipe/start "$dest/bin/start"
chmod 755 "$dest/bin/start"
cp /recipe/{profiles,check}.py "$root/tmp/"
chroot "$root" /bin/bash -ec '
cd /opt/vision
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=$PWD:$PWD/python
sha256sum -c --quiet SHA256SUMS
sha256sum models/fuel-512/best.onnx scripts/build_engine.sh >engine-inputs.sha256
python3 /tmp/profiles.py
python3 /tmp/check.py'
cp /recipe/custom-vision.service "$root/etc/systemd/system/"
echo 'u cv1086 - "1086 Vision" /var/lib/custom-vision /usr/sbin/nologin' >"$root/usr/lib/sysusers.d/cv1086.conf"
chroot "$root" /usr/bin/systemd-sysusers /usr/lib/sysusers.d/cv1086.conf
chroot "$root" /usr/bin/id cv1086
cd "$root"
find opt/vision etc/systemd/system/custom-vision.service usr/lib/sysusers.d/cv1086.conf -type f -print0 |sort -z|xargs -0 sha256sum >/work/vision.sha256
du -sh opt/vision
