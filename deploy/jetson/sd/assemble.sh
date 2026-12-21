#!/bin/bash
set -euo pipefail
cd /work
test -f sd-blob.img && test ! -L sd-blob.img
test ! -e app.ext4
test ! -e 1086-objects-orin-nano.img
dd if=sd-blob.img of=app.ext4 bs=1M skip=1493 count=21468 conv=excl status=none
e2fsck -fp app.ext4
python /recipe/overlay.py
e2fsck -fn app.ext4
root=/check/rootfs
# Check what landed in ext4, including first-boot scripts and all native libraries.
mv "$root/opt/vision" /tmp/built
rm "$root/etc/systemd/system/custom-vision.service" "$root/usr/lib/sysusers.d/cv1086.conf"
for file in /opt/vision /etc/systemd/system/custom-vision.service /usr/lib/sysusers.d/cv1086.conf; do
    debugfs -R "rdump $file $root$(dirname "$file")" app.ext4
done
debugfs -R 'stat /etc/systemd/system/multi-user.target.wants/custom-vision.service' app.ext4 |grep -F '"/etc/systemd/system/custom-vision.service"'
debugfs -R 'stat /etc/systemd/system/default.target' app.ext4 |grep -F 'nv-oem-config.target'
(cd "$root"; sha256sum -c --quiet /work/vision.sha256)
test -x "$root/opt/vision/bin/start"
chroot "$root" /bin/bash -ec '
cd /opt/vision
export PYTHONPATH=$PWD:$PWD/python OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
sha256sum -c --quiet engine-inputs.sha256
bash -n bin/start
python3 /tmp/check.py'
# Reuse all NVIDIA bytes outside APP, including the two original GPTs.
out=1086-objects-orin-nano.img
test ! -e "$out.partial"
{
    dd if=sd-blob.img bs=1M count=1493 status=none
    cat app.ext4
    dd if=sd-blob.img bs=1M skip=22961 status=none
} >"$out.partial"
test "$(stat -c %s "$out.partial")" = 24086839296
sgdisk -v "$out.partial" | grep 'No problems found'
cmp -n $((1493*1048576)) sd-blob.img "$out.partial"
cmp -i $((22961*1048576)) sd-blob.img "$out.partial"
cmp -n $((21468*1048576)) app.ext4 "$out.partial" 0 $((1493*1048576))
mv "$out.partial" "$out"
sha256sum "$out" | tee "$out.sha256"
