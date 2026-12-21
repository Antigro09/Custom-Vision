"""Install only into the APP partition file extracted from the pinned SD image."""
from pathlib import Path
import json
import re
import stat
import subprocess

fs = Path("/work/app.ext4")
root = Path("/check/rootfs")
assert fs.is_file() and not fs.is_symlink()
table = json.loads(subprocess.check_output(["sfdisk", "-J", "sd-blob.img"]))["partitiontable"]
app = table["partitions"][0]
assert table["label"] == "gpt" and table["sectorsize"] == 512
assert (app["name"], app["start"], app["size"]) == ("APP", 3057664, 43966464)
assert app["size"] * 512 == fs.stat().st_size
release = subprocess.check_output(["debugfs", "-R", "cat /etc/nv_tegra_release", fs])
assert release.startswith(b"# R36 (release), REVISION: 4.4,")
commands = []
base = root/"opt/vision"
for source in [base, *sorted(base.rglob("*")), root/"etc/systemd/system/custom-vision.service",
               root/"usr/lib/sysusers.d/cv1086.conf"]:
    dst = "/" + str(source.relative_to(root))
    if source.is_symlink() or not re.fullmatch(r"[ A-Za-z0-9_@/+,.:()=~%-]+", dst):
        raise ValueError(dst)
    if source.is_dir():
        commands.append(f'mkdir "{dst}"')
    elif source.is_file():
        commands.append(f'write "{source}" "{dst}"')
    else:
        raise ValueError(dst)
    mode = source.stat().st_mode
    if mode & (stat.S_ISUID | stat.S_ISGID | 0o022):
        raise ValueError(f"Unexpected permissions on {dst}")
    commands.append(f'set_inode_field "{dst}" mode 0{mode:o}')
commands.append("symlink /etc/systemd/system/multi-user.target.wants/custom-vision.service "
                "/etc/systemd/system/custom-vision.service")
proc = subprocess.run(["debugfs", "-w", "-f", "-", fs], input="\n".join(commands)+"\n",
                      capture_output=True, text=True, check=True)
errors = [s for s in proc.stderr.splitlines() if s and not s.startswith("debugfs ")]
if errors:
    raise RuntimeError(errors[:8])
print(f"Applied {len(commands)} operations without changing OEM setup or boot firmware")
