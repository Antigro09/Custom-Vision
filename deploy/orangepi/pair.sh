#!/bin/bash
# One dedicated local operator key. Never put private key material in a build context.
set -euo pipefail
umask 077
cd "$(dirname "$0")/../.."
mkdir -p build/orangepi
file="${VISION_IDENTITY:-$HOME/.ssh/1086_orangepi5}"
if [[ ! -e "$file" && ! -e "$file.pub" ]]; then
  mkdir -p "$(dirname "$file")"
  ssh-keygen -q -t ed25519 -C "1086 practice vision" -N "" -f "$file"
fi
test -f "$file.pub" || { echo 'Missing public key. Set VISION_IDENTITY to an Ed25519 key pair.' >&2; exit 1; }
ssh-keygen -lf "$file.pub" >/dev/null
awk 'NR == 1 && $1 == "ssh-ed25519" {print $1, $2} END {if(NR!=1)exit 1}' "$file.pub" >build/orangepi/operator.pub
test -s build/orangepi/operator.pub
printf 'Paired with %s.pub\n' "$file"
