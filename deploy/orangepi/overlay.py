"""Populate one private ext4 file without mounting a block device or running privileged Docker."""
from pathlib import Path
import re
import shutil
import subprocess
import sys

root = Path("/tmp/payload")
fs = Path("/tmp/root.ext4")
recipe = Path(__file__).resolve().parent
commands = []


def read(path):
    return subprocess.run(["debugfs", "-R", "cat "+path, str(fs)], check=True,
                          text=True, capture_output=True).stdout


def attr(dst, key, value):
    commands.append(f'set_inode_field "{dst}" {key} {value}')


def put(dst, text, mode=0o644, *, replace=False, group=0):
    src = root / "overlay" / dst.lstrip("/")
    src.parent.mkdir(parents=True, exist_ok=True)
    src.write_text(text)
    if replace:
        commands.append(f'rm "{dst}"')
    commands.append(f'write "{src}" "{dst}"')
    attr(dst, "mode", oct(0o100000|mode).replace("0o","0"))
    if group:
        attr(dst,"gid",group)


def account():
    # Pre-provision one unprivileged operator. No shared password, inherited host keys,
    # root autologin or privileged first-login prompts are shipped.
    for filename, item in (
        ("passwd", "vision:x:1086:1086:FRC vision:/home/vision:/bin/bash"),
        ("shadow", "vision:*:20000:0:99999:7:::"),
        ("group", "vision:x:1086:"),
        ("gshadow","vision:!::")):
        path = "/etc/"+filename
        source = read(path)
        if not source or re.search(r"^vision:",source,flags=re.M):
            raise ValueError("unexpected Armbian account table")
        rows = []
        for line in source.splitlines():
            fields = line.split(":")
            if filename in ("passwd","group") and fields[2] == "1086":
                raise ValueError("UID/GID in use")
            if filename=="shadow" and fields[0]=="root":
                fields[1:3] = ["!", "20000"]
            if filename in ("group","gshadow") and fields[0] in ("video","adm"):
                fields[-1] = ",".join(filter(None, (fields[-1],"vision")))
            rows.append(":".join(fields))
        private = filename.endswith("shadow")
        put(path, "\n".join(rows+[item])+"\n", 0o640 if private else 0o644,
            replace=True,group=42 if private else 0)
    for path in ["/root/.not_logged_in_yet",
                 "/etc/systemd/system/getty@.service.d/override.conf",
                 "/etc/systemd/system/serial-getty@.service.d/override.conf"]:
        commands.append(f'rm "{path}"')
    for name in ("ed25519","ecdsa","rsa"):
        for suffix in ("", ".pub"):
            commands.append(f'rm "/etc/ssh/ssh_host_{name}_key{suffix}"')
    put("/etc/ssh/sshd_config.d/00-1086.conf","""PermitRootLogin no
PasswordAuthentication no
KbdInteractiveAuthentication no
PubkeyAuthentication yes
AuthenticationMethods publickey
AllowUsers vision
AllowTcpForwarding local
PermitOpen 127.0.0.1:5801 localhost:5801
X11Forwarding no
""")
    put("/etc/default/armbian-firstrun","OPENSSHD_REGENERATE_HOST_KEYS=false\n",replace=True)
    commands.append('mkdir "/etc/systemd/system/ssh.service.d"')
    put("/etc/systemd/system/ssh.service.d/10-1086-hostkeys.conf",
        "[Service]\nExecStartPre=\nExecStartPre=/usr/bin/ssh-keygen -A\nExecStartPre=/usr/sbin/sshd -t\n")
    attr("/etc/sudoers.d/armbian-newt-colors","mode","0100440")
    put("/etc/sudoers.d/1086-vision",
        "vision ALL=(root) NOPASSWD: /usr/bin/systemctl start custom-vision.service, "
        "/usr/bin/systemctl stop custom-vision.service, /usr/bin/systemctl restart custom-vision.service, "
        "/usr/bin/systemctl poweroff\n",0o440)
    key = Path("/work/operator.pub")
    subprocess.run(["ssh-keygen","-l","-f",str(key)],check=True,stdout=subprocess.DEVNULL)
    parts = key.read_text().strip().split()
    if parts[0] != "ssh-ed25519" or len(key.read_text().splitlines()) != 1:
        raise ValueError("one plain Ed25519 public key required")
    ssh = root/"home/vision/.ssh"
    ssh.mkdir(mode=0o700)
    auth = ssh/"authorized_keys"
    auth.write_text(" ".join(parts[:2])+"\n")
    auth.chmod(0o600)
    (root/"home/vision").chmod(0o750)


def host():
    put("/etc/hostname","tags1086\n",replace=True)
    put("/etc/hosts",read("/etc/hosts").replace("orangepi5","tags1086"),replace=True)
    commands.append('mkdir "/etc/systemd/resolved.conf.d"')
    put("/etc/systemd/resolved.conf.d/1086.conf","[Resolve]\nMulticastDNS=yes\n")
    for prefix in ("eth","lan"):
        path = f"/etc/systemd/network/10-netplan-all-{prefix}-interfaces.network.d"
        commands.append(f'mkdir "{path}"')
        put(path+"/1086.conf","[Network]\nMulticastDNS=yes\nLinkLocalAddressing=yes\n")
    put("/etc/systemd/system/custom-vision.service",(recipe/"custom-vision.service").read_text())
    commands.append("symlink /etc/systemd/system/multi-user.target.wants/custom-vision.service "
                    "/etc/systemd/system/custom-vision.service")


def install():
    for base in (root/"home/vision", root/"opt/vision"):
        for src in [base,*sorted(base.rglob("*"))]:
            path = "/"+str(src.relative_to(root))
            if src.is_symlink() or not re.fullmatch(r"[ A-Za-z0-9_@/+,.:()=~%-]+",path):
                raise ValueError("unexpected application path "+path)
            if src.is_dir():
                commands.append(f'mkdir "{path}"')
            elif src.is_file():
                commands.append(f'write "{src}" "{path}"')
            else:
                raise ValueError(path)
            attr(path,"mode","0"+format(src.stat().st_mode, "o"))
            if path.startswith("/home/vision"):
                attr(path,"uid",1086)
                attr(path,"gid",1086)
    commands.append("stats")
    script = Path("/tmp/overlay.commands")
    script.write_text("\n".join(commands)+"\n")
    out = subprocess.run(["debugfs","-w","-f",str(script),str(fs)],capture_output=True,text=True)
    # debugfs can exit successfully when a command within a batch failed.
    errors = [line for line in out.stderr.splitlines() if line and not line.startswith("debugfs ")]
    if out.returncode or errors:
        raise RuntimeError("debugfs failed "+str(errors[:10]))
    print(f"Applied {len(commands)} filesystem operations")


if __name__ == "__main__":
    if not fs.is_file() or "BOARD=orangepi5\n" not in read("/etc/armbian-release"):
        sys.exit("Wrong board or missing filesystem")
    account()
    host()
    install()
