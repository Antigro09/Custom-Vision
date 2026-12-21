#!/bin/bash
# The directory is an ext4 readback inside the disposable ARM build container.
set -euo pipefail
root=$1
test -f "$root/etc/systemd/system/custom-vision.service"
test -L "$root/etc/systemd/system/multi-user.target.wants/ssh.service"
test -L "$root/etc/systemd/system/multi-user.target.wants/systemd-networkd.service"
test -L "$root/etc/systemd/system/sysinit.target.wants/systemd-resolved.service"
test -f "$root/etc/systemd/system/ssh.service.d/10-1086-hostkeys.conf"
cmp "$root/home/vision/.ssh/authorized_keys" /work/operator.pub
test -L "$root/etc/systemd/system/multi-user.target.wants/custom-vision.service"
test "$(stat -c %u "$root/home/vision/.ssh/authorized_keys")" = 1086
test "$(stat -c %a "$root/home/vision/.ssh/authorized_keys")" = 600
test ! -e "$root/root/.not_logged_in_yet"
test ! -e "$root/etc/ssh/ssh_host_ed25519_key"
test ! -e "$root/etc/systemd/system/getty@.service.d/override.conf"
test ! -e "$root/etc/systemd/system/serial-getty@.service.d/override.conf"
test "$(cat "$root/etc/hostname")" = tags1086
! grep -r --include='*.py' 'BEGIN OPENSSH PRIVATE KEY' "$root/home/vision"
# Only the temporary check copy gets ephemeral SSH host keys, never the flash image.
mkdir -p "$root"/{dev,tmp,run/sshd}
touch "$root/dev/null"
chmod 666 "$root/dev/null"
chmod 1777 "$root/tmp"
chroot "$root" /usr/bin/ssh-keygen -A
chroot "$root" /usr/sbin/sshd -T >/tmp/ssh.status
grep -Fx 'permitrootlogin no' /tmp/ssh.status
grep -Fx 'passwordauthentication no' /tmp/ssh.status
grep -Fx 'authenticationmethods publickey' /tmp/ssh.status
grep -Fx 'allowusers vision' /tmp/ssh.status
chroot "$root" /usr/sbin/visudo -c
grep -Fx 'allowtcpforwarding local' /tmp/ssh.status
grep -F '127.0.0.1:5801' /tmp/ssh.status
grep -F 'dhcp4: yes' "$root/etc/netplan/10-dhcp-all-interfaces.yaml"
grep -Fx 'MulticastDNS=yes' "$root/etc/systemd/network/10-netplan-all-eth-interfaces.network.d/1086.conf"
# Exercise public key login on the disposable readback only. The actual operator
# keypair never enters the container. No ports are published outside this test.
ssh-keygen -q -t ed25519 -N "" -f /tmp/login-check
cat /tmp/login-check.pub >> "$root/home/vision/.ssh/authorized_keys"
chroot "$root" /usr/sbin/sshd -D -e -o ListenAddress=127.0.0.1 -p 2222 >/tmp/sshd.log 2>&1 &
sshd_pid=$!
if ! ssh -i /tmp/login-check -o BatchMode=yes -o ConnectTimeout=5 -o ConnectionAttempts=3 \
    -o StrictHostKeyChecking=accept-new -o UserKnownHostsFile=/tmp/known-host -p 2222 \
    vision@127.0.0.1 'test "$(id -u)" = 1086 && test -x /opt/vision/bin/vision && id'; then
  cat /tmp/sshd.log
  exit 1
fi
kill "$sshd_pid"
wait "$sshd_pid" || true
vision() { chroot --userspec=1086:1086 --groups=44 "$root" /opt/vision/bin/vision "$@"; }
vision -m custom_vision.app --config config/local.yaml --check
vision - <<'PY'
import cv2, numpy as np, ntcore, os, sys, subprocess, time
from custom_vision.config import load_config
from custom_vision.app import make_detector
from custom_vision.practice import tag_frame
from custom_vision.nt_clock import NtClockAdapter
from custom_vision.publisher import Publisher
from custom_vision.dashboard import Dashboard
from urllib.request import urlopen
cfg = load_config("config/local.yaml")
assert os.geteuid() == 1086 and cfg["device_role"] == "orange_pi_5_tags"
assert cfg["networktables"]["enabled"] and cfg["dashboard"]["host"] == "127.0.0.1"
from custom_vision.season import java
from custom_vision.java_stream import HEADER
assert cfg["networktables"]["java_stream"] and "CustomCamera.tags" in java(cfg)
assert java(load_config("config/four-camera-template.yaml")).count("CustomCamera.tags") == 4
assert "class TagCameras " in java(cfg, class_file=True)
assert os.access("calibration",os.W_OK) and os.access("config/local.yaml",os.W_OK)
assert NtClockAdapter(ntcore).supported
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
gray = np.full((800,1280),255,np.uint8)
for i in range(2):
    x = 240+480*i
    gray[300:480,x:x+180] = cv2.aruco.generateImageMarker(dictionary,101+i,180)
for backend in ("native","pupil"):
    p = cfg["pipelines"][0]
    p["settings"]["backend"] = backend
    detector = make_detector(p,cfg)
    found = detector.process(gray)
    assert sorted(d["id"] for d in found)==[101,102] and not any(d["pose_valid"] for d in found)
    detector_detections = detector.localization.enrich(found,gray.shape)["detections"]
    if hasattr(detector,"close"): detector.close()
    print(backend, "detected both uncalibrated practice tags")
# Exercise the installed ARM64 CPU solver against an in-memory scene. Keep the
# image uncalibrated and the existing uncalibrated transport check independent.
from custom_vision.native_apriltags import native_capabilities
from scripts.demo_apriltags import fixture
caps = native_capabilities()
assert caps["available"] and not any(caps[k] for k in (
    "cuda_preprocess", "cuda_pose_compiled", "cuda_apriltag_compiled", "cuda_multitag_compiled"))
pose_cfg = load_config("config/local.yaml")
image, calibration, layout = fixture()
pipeline = pose_cfg["pipelines"][0]
pipeline["calibration_data"] = calibration
pose_cfg["field_layout_data"] = layout
detector = make_detector(pipeline, pose_cfg)
try:
    mono = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    pose = detector.localization.enrich(detector.process(mono), mono.shape)["localization"]
    assert pose["valid"] and pose["pose_device"] == "cpu" and pose["method"] == "multitag_pnp"
    assert sorted(pose["used_tag_ids"]) == [7, 12, 20] and pose["field_to_robot"] is None
    np.testing.assert_allclose(pose["field_to_camera"]["translation_m"], [1., 2., .6], atol=.03)
    print("ARM64 CPU MultiTag 3D synthetic pose passed without a robot mount or CUDA")
finally:
    detector.close()
subprocess.run(["v4l2-ctl","--version"],check=True)
ui = Dashboard(cfg["dashboard"])
try:
    assert urlopen("http://127.0.0.1:5801/",timeout=3).status == 200
finally:
    ui.close()
server = ntcore.NetworkTableInstance.create()
server.startServer("/tmp/nttest.json","127.0.0.1")
sub = server.getDoubleArrayTopic("/test/front_tags/practice_pose_v1").subscribe([])
driver = server.getRawTopic("/test/front_tags/camera_v1").subscribe("raw",b"")
pub = Publisher(dict(enabled=True,server="127.0.0.1",table="/test",java_stream=True))
try:
    for i in range(150):
        data=dict(connected=True,frame_id=i,pipeline="front_tags",boot_id="test",type="apriltag",
                  frame_size=[1280,800],detections=detector_detections,
                  capture_monotonic_us=time.monotonic_ns()//1000,latency_ms=0,_practice_tag=0)
        pub.publish(data)
        time.sleep(.02)
        if len(sub.get())==7 and sub.get()[3]>0 and driver.get(): break
    assert len(sub.get())==7 and sub.get()[3]>0 and sub.get()[-1]==0
    header = HEADER.unpack_from(driver.get())
    assert header[0] == b"CV01" and header[-4] == 2 and header[1] == 3
    print("ARM64 loopback NT4 Java driver, browser and camera-independent detector checks passed")
finally:
    pub.close()
    sub.close()
    driver.close()
    server.stopServer()
    server.destroy(server)
PY
