#!/usr/bin/env python3
"""Build a USB recovery disk file from a verified Team 1086 SD image. Linux, no mounts."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import uuid

if __package__:
    from .prepare import FINAL_SHA, SLOT
else:
    from prepare import FINAL_SHA, SLOT

PI = "orangepi5"
JETSON_V1 = "a6642260ef2fd1233d7dfaf08744abaa37b969dfb915ac17b728f696ffc37720"
# Hash of the uncompressed release with its original public-key placeholder.
UNPAIRED = "f6bd58e6504cf96ff86cac4754f196fb89746490758139080c83daff204cea4e"
PAIR_OFFSET = 61816832
OUTPUT = {PI: "1086-tags-orangepi5-usb.img", "jetson": "1086-objects-orin-nano-usb.img"}
MIB = 1 << 20


def require(condition, message):
    if not condition:
        raise ValueError(message)


def run(*args):
    return subprocess.check_output(args, text=True, env={**os.environ, "LC_ALL": "C"})


def layout(image):
    data = json.loads(run("sfdisk", "-J", image))["partitiontable"]
    require(data["label"] == "gpt" and data["sectorsize"] == 512, "Expected 512-byte GPT")
    return data


def verify_layout(old, new):
    def geometry(table):
        return [{k: v for k, v in part.items() if k not in ("uuid", "node")}
                for part in table["partitions"]]

    def ids(table):
        return {uuid.UUID(s) for s in [table["id"], *(p["uuid"] for p in table["partitions"])]}

    require(geometry(old) == geometry(new), "Partition layout changed")
    require(len(ids(new)) == len(new["partitions"]) + 1 and ids(old).isdisjoint(ids(new)),
            "Missing or reused GPT identity")


def source_digest(stream, board):
    digest = hashlib.sha256()
    if board == PI:
        digest.update(stream.read(PAIR_OFFSET))
        key = stream.read(len(SLOT))
        require(re.fullmatch(rb"ssh-ed25519 [A-Za-z0-9+/]{68}\n", key), "Pair the Pi image first")
        digest.update(SLOT)
    for block in iter(lambda: stream.read(8 * MIB), b""):
        digest.update(block)
    return digest.hexdigest()


def root_changes(board, read, old, new, part):
    if board == PI:
        env, fstab = "/boot/armbianEnv.txt", "/etc/fstab"
        before = {env: read(env), fstab: read(fstab)}
        require(before[env].splitlines().count("rootdev=UUID=" + old) == 1 and
                len(re.findall(r"^rootdev=", before[env], re.M)) == 1, "Unexpected Pi boot target")
        roots = [line.split()[0] for line in before[fstab].splitlines()
                 if not line.lstrip().startswith("#") and len(line.split()) >= 2 and line.split()[1] == "/"]
        require(roots == ["UUID=" + old], "Unexpected Pi root mount")
        return {path: value.replace(old, new) for path, value in before.items()}
    path = "/boot/extlinux/extlinux.conf"
    original = read(path)
    appends = re.findall(r"^\s*APPEND[ \t]+(.+)$", original, re.M)
    require(len(appends) == 1 and re.findall(r"\broot=\S+", appends[0]) == ["root=/dev/mmcblk0p1"]
            and "INITRD /boot/initrd" in original, "Unexpected Jetson boot target")
    return {path: original.replace("root=/dev/mmcblk0p1", f"root=PARTUUID={uuid.UUID(part)}")}


def approved_inputs(board, kitbot_sha256=None):
    if kitbot_sha256 is None:
        return (UNPAIRED,) if board == PI else (JETSON_V1, FINAL_SHA)
    require(board == "jetson" and re.fullmatch(r"[0-9a-f]{64}", kitbot_sha256)
            and kitbot_sha256 not in (JETSON_V1, FINAL_SHA, UNPAIRED),
            "Use the trusted SHA-256 printed by the private Kitbot SD build")
    return (kitbot_sha256,)


def check_kitbot(config, service, link, launcher):
    require("model_path: /var/lib/custom-vision/v8-fp16.engine" in config
            and "temporal_robots: true" in config and "group_fuel: true" in config
            and "java_stream: true" in config, "Expected the private V8 profile")
    require("/etc/systemd/system/world-model.service" in link
            and "ExecStart=/opt/1086-world/start" in service and "User=cv1086" in service
            and "/opt/vision/paired-start" in launcher, "Missing paired startup")


def customize(board, root, part, *, kitbot=False):
    def fs_uuid():
        return run("blkid", "-p", "-s", "UUID", "-o", "value", root).strip()

    def read(path):
        return run("debugfs", "-R", "cat " + path, root)

    run("e2fsck", "-fp", root)
    old, new = fs_uuid(), str(uuid.uuid4())
    changes = root_changes(board, read, old, new, part)
    run("tune2fs", "-U", new, root)
    require(new != old and fs_uuid() == new, "ext4 UUID change failed")
    marker = "/etc/1086-recovery"
    changes[marker] = f"board={board}\nmedium=usb\nversion=1\n"
    if kitbot:
        changes[marker] += "profile=v8-shadow\n"
    # Use constant paths in debugfs commands. Verify results since debugfs may exit 0 on error.
    scratch = root.parent / "replacement"
    for path, value in changes.items():
        scratch.write_text(value)
        commands = [] if path == marker else ["rm " + path]
        commands += [f"write replacement {path}", f"set_inode_field {path} mode 0100644"]
        subprocess.run(["debugfs", "-w", "-f", "-", root.name], cwd=root.parent, check=True,
                       input="\n".join(commands) + "\n", text=True)
    run("e2fsck", "-fn", root)
    for path, value in changes.items():
        require(read(path) == value, "Boot file readback failed for " + path)
    link = "/etc/systemd/system/multi-user.target.wants/custom-vision.service"
    require('/etc/systemd/system/custom-vision.service' in run("debugfs", "-R", "stat " + link, root)
            and "ExecStart=" in read("/etc/systemd/system/custom-vision.service"), "Missing boot service")
    config = read("/home/vision/Custom-Vision/config/local.yaml" if board == PI
                  else "/opt/vision/config/factory.yaml")
    require("networktables:\n  enabled: true\n  team: 1086\n" in config, "Incorrect NT4 settings")
    if kitbot:
        unit = "/etc/systemd/system/world-model.service"
        check_kitbot(config, read(unit),
                     run("debugfs", "-R", "stat " + link.replace("custom-vision", "world-model"), root),
                     read("/opt/vision/bin/start"))
    print(f"Root UUID {new}, PARTUUID {part.lower()}", flush=True)


def copy_bytes(src, dst, count):
    while count:
        data = src.read(min(count, 8 * MIB))
        require(data, "Truncated partition")
        dst.write(data)
        count -= len(data)


def build(board, source, directory, *, kitbot_sha256=None):
    pins = approved_inputs(board, kitbot_sha256)
    private = kitbot_sha256 is not None
    output = directory / ("1086-objects-orin-nano-v8-shadow-usb.img" if private else OUTPUT[board])
    checksum = output.with_suffix(".img.sha256")
    require(source.is_file() and not source.is_symlink(), "Expected a regular prepared SD image")
    require(not any(p.exists() or p.is_symlink() for p in (output, checksum)), "Output exists")
    with tempfile.TemporaryDirectory(dir=directory) as tmp:
        image, root = Path(tmp) / "usb.img", Path(tmp) / "root.ext4"
        print("Checking", source, flush=True)
        with source.open("rb") as src:
            require(source_digest(src, board) in pins,
                    "Incorrect private Kitbot checksum" if private else
                    "Expected a prepared v1 Pi or v1/v2 Jetson image for this board")
            before = layout(source)
            primary = before["partitions"][0]
            require(primary["name"] == ("rootfs" if board == PI else "APP"), "Wrong partition")
            offset, length = primary["start"] * 512, primary["size"] * 512
            src.seek(0)
            print("Extracting root filesystem", flush=True)
            with image.open("xb") as out, root.open("xb") as fs:
                copy_bytes(src, out, offset)
                copy_bytes(src, fs, length)
                out.seek(length, 1)
                shutil.copyfileobj(src, out, 8 * MIB)
        run("sgdisk", "-G", image)
        after = layout(image)
        verify_layout(before, after)
        customize(board, root, after["partitions"][0]["uuid"], kitbot=private)
        require(root.stat().st_size == length, "Root volume size changed")
        print("Writing and checking USB image", flush=True)
        with image.open("r+b") as out, root.open("rb") as fs:
            out.seek(offset)
            copy_bytes(fs, out, length)
            out.flush()
            os.fsync(out.fileno())
        require(image.stat().st_size == source.stat().st_size, "Disk size changed")
        require("No problems found" in run("sgdisk", "-v", image), "GPT verification failed")
        with image.open("rb") as result, root.open("rb") as fs, source.open("rb") as src:
            # Compare every non-GPT byte before root, including the SPI-independent boot payload.
            src.seek(34 * 512)
            result.seek(34 * 512)
            while result.tell() < offset:
                n = min(offset - result.tell(), 8 * MIB)
                require(result.read(n) == src.read(n), "Non-root boot data changed")
            for block in iter(lambda: fs.read(8 * MIB), b""):
                require(result.read(len(block)) == block, "Root readback mismatch")
            result.seek(0)
            digest = hashlib.file_digest(result, "sha256").hexdigest()
        image.rename(output)
        with checksum.open("x") as f:
            f.write(f"{digest}  {output.name}\n")
        print(digest, output, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", choices=OUTPUT)
    parser.add_argument("source", type=Path)
    parser.add_argument("--kitbot-sha256",
                        help="Only for private V8 disks. Use the trusted digest from private_image.")
    args = parser.parse_args()
    os.umask(0o077)
    build(args.board, args.source, Path.cwd(), kitbot_sha256=args.kitbot_sha256)
