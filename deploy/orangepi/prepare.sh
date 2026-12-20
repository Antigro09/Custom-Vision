#!/bin/bash
# Operate on a copy of a known single-partition image, with no mounts or block devices.
set -euo pipefail
cd /work
base=base/Armbian_26.11.3_Orangepi5_trixie_vendor_6.1.172_minimal.img.xz
echo "3dbe5aa4d438383f69e15d7fe0a2e57d6f218d078f3ea2f2ace523904f21aeb0  $base" | sha256sum -c -
gpg --batch --import base/image-key.gpg
gpg --batch --status-fd 1 --verify "$base.asc" "$base" | grep -F "VALIDSIG DF00FAF1C577104B50BF1D0093D6889F9F0E78D5 "
xz -dc "$base" >/tmp/image.img
sfdisk -J /tmp/image.img >/tmp/original.json
python - <<'PY'
import json
p=json.load(open("/tmp/original.json"))["partitiontable"]
assert p["label"]=="gpt" and p["sectorsize"]==512 and len(p["partitions"])==1
entry=p["partitions"][0]
assert entry["start"]==32768 and entry["size"]==3962880 and entry["name"]=="rootfs"
PY
dd if=/tmp/image.img bs=1M skip=16 count=1935 of=/tmp/root.ext4 status=none
e2fsck -fp /tmp/root.ext4
truncate -s 2560M /tmp/root.ext4
resize2fs /tmp/root.ext4
mkdir -p /tmp/payload
tar xf payload.tar -C /tmp/payload
(cd /tmp/payload && sha256sum --quiet -c /work/payload.sha256)
python /recipe/overlay.py
e2fsck -fn /tmp/root.ext4
# Read every installed byte back out of ext4, then exercise it in the target root.
mkdir /tmp/rootfs
debugfs -R 'rdump / /tmp/rootfs' /tmp/root.ext4 > /tmp/readback.log 2>&1
(cd /tmp/rootfs && sha256sum --quiet -c /work/payload.sha256)
bash /recipe/check.sh /tmp/rootfs
# Preserve the Rockchip boot area, unique partition identifiers, name, filesystem and start.
dd if=/tmp/image.img bs=512 skip=34 count=32734 status=none | sha256sum >/tmp/loader.sha
truncate -s 2577M /tmp/image.img
sgdisk -e /tmp/image.img
sgdisk -d 1 -n 1:32768:5275647 -u 1:D8D261DE-A2B8-4D9F-9B77-6963C9E323B0 \
    -t 1:B921B045-1DF0-41C3-AF44-4C6F280D3FAE -c 1:rootfs /tmp/image.img
dd if=/tmp/root.ext4 of=/tmp/image.img bs=1M seek=16 conv=notrunc status=none
dd if=/tmp/image.img bs=512 skip=34 count=32734 status=none | sha256sum -c /tmp/loader.sha
sgdisk -v /tmp/image.img |tee /tmp/partition-check
grep -q 'No problems found' /tmp/partition-check
sfdisk -J /tmp/image.img >/tmp/new.json
python - <<'PY'
import json
old,new=(json.load(open("/tmp/"+name+".json"))["partitiontable"] for name in ("original","new"))
old["partitions"][0]["size"]=2560*2048
assert old["id"]==new["id"] and old["partitions"]==new["partitions"]
PY
cmp -n $((2560*1024*1024)) /tmp/root.ext4 /tmp/image.img 0 $((16*1024*1024))
if [[ "${CHECK_ONLY:-}" == 1 ]]; then echo "Readback OK"; exit 0; fi
target=1086-tags-orangepi5-arm64.img.xz
xz -T2 -3 -c /tmp/image.img > "$target.partial"
xz -t "$target.partial"
mv "$target.partial" "$target"
sha256sum "$target" > "$target.sha256"
cat "$target.sha256"
