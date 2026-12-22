import io
import uuid

import pytest

from deploy.images import fallback, usb


def test_pi_updates_boot_and_mount_together():
    files = {"/boot/armbianEnv.txt": "rootdev=UUID=old\nconsole=both\n",
             "/etc/fstab": "UUID=old / ext4 defaults 0 1\ntmpfs /tmp tmpfs defaults 0 0\n"}
    changes = usb.root_changes(usb.PI, files.get, "old", "new", None)
    assert changes == {key: val.replace("old", "new") for key, val in files.items()}
    for path, bad in [("/boot/armbianEnv.txt", "rootdev=UUID=old\nrootdev=UUID=sd\n"),
                      ("/etc/fstab", "UUID=old /data ext4 defaults 0 1\n")]:
        with pytest.raises(ValueError):
            usb.root_changes(usb.PI, {**files, path: bad}.get, "old", "new", None)


def test_jetson_uses_last_explicit_partition_id():
    part = str(uuid.uuid4())
    line = "INITRD /boot/initrd\n  APPEND ${cbootargs} root=/dev/mmcblk0p1 rw rootwait\n"
    changes = usb.root_changes("jetson", lambda _: line, "", "", part.upper())
    assert changes["/boot/extlinux/extlinux.conf"] == line.replace("/dev/mmcblk0p1", "PARTUUID=" + part)
    for bad in [line + line, line.replace("rw", "rw root=/dev/sda1"), line.replace("INITRD", "OTHER")]:
        with pytest.raises(ValueError):
            usb.root_changes("jetson", lambda _: bad, "", "", part)


def test_gpt_preserves_geometry_and_disallows_duplicate_ids():
    def table():
        return {"id": str(uuid.uuid4()), "partitions": [
            {"uuid": str(uuid.uuid4()), "start": 2048, "size": 2048, "name": "APP"}]}
    old, new = table(), table()
    usb.verify_layout(old, new)
    for key in ("start", "size", "name", "uuid"):
        changed = table()
        changed["partitions"][0][key] = old["partitions"][0]["uuid"]
        with pytest.raises(ValueError):
            usb.verify_layout(old, changed)


def test_reject_unpaired_and_truncated_inputs(monkeypatch, tmp_path):
    monkeypatch.setattr(usb, "PAIR_OFFSET", 0)
    with pytest.raises(ValueError, match="Pair"):
        usb.source_digest(io.BytesIO(usb.SLOT), usb.PI)
    with pytest.raises(ValueError, match="Truncated"):
        usb.copy_bytes(io.BytesIO(b"x"), io.BytesIO(), 2)
    bad = tmp_path / "bad.img"
    bad.write_bytes(b"bad")
    with pytest.raises(ValueError, match="prepared v1"):
        usb.build("jetson", bad, tmp_path)
    assert list(tmp_path.iterdir()) == [bad]


def test_spi_order():
    data = b"bootcmd=bootflow scan -lb\0boot_targets=mmc1 mmc0 nvme scsi usb pxe dhcp spi\0"
    assert fallback.inspect_spi(data).startswith("mmc1 mmc0")
    for bad in [b"", data.replace(b"mmc1 mmc0 nvme scsi usb", b"usb mmc1 mmc0")]:
        with pytest.raises(ValueError):
            fallback.inspect_spi(bad)


def test_boot_order_keeps_other_entries_and_provides_restore():
    status = "BootOrder: 000A,0002,0003,0001\nBoot0001* UEFI SD Device\nBoot0002* UEFI USB Drive\n"
    assert fallback.plan(status, "0001", "0002") == ("0001,0002,000A,0003", "000A,0002,0003,0001")
    for bad in [status + "BootNext: 000A\n", status.replace("USB", "NVMe"),
                status.replace("0001*", "0001 "), status.replace("000A", "0002")]:
        with pytest.raises(ValueError):
            fallback.plan(bad, "0001", "0002")


def test_kitbot_usb_keeps_release_pins_separate():
    assert usb.approved_inputs(usb.PI) == (usb.UNPAIRED,)
    assert usb.approved_inputs("jetson") == (usb.JETSON_V1, usb.FINAL_SHA)
    pin = "3" * 64
    assert usb.approved_inputs("jetson", pin) == (pin,)
    for bad in ["", "5" * 63, "X" * 64, usb.FINAL_SHA, usb.JETSON_V1, usb.UNPAIRED]:
        with pytest.raises(ValueError):
            usb.approved_inputs("jetson", bad)
    with pytest.raises(ValueError):
        usb.approved_inputs(usb.PI, pin)


def test_kitbot_usb_requires_both_services_and_the_right_model():
    fields = [
        "model_path: /var/lib/custom-vision/v8-fp16.engine\n"
        "temporal_robots: true\ngroup_fuel: true\njava_stream: true\n",
        "User=cv1086\nExecStart=/opt/1086-world/start\n",
        'Fast link dest: "/etc/systemd/system/world-model.service"',
        ". /opt/vision/paired-start",
    ]
    usb.check_kitbot(*fields)
    for index in range(len(fields)):
        broken = fields.copy()
        broken[index] = ""
        with pytest.raises(ValueError):
            usb.check_kitbot(*broken)
