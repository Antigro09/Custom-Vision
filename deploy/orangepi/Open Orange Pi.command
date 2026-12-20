#!/bin/bash
# Keep OpenSSH in the foreground for first-use host key confirmation.
set -euo pipefail
cd "$(dirname "$0")"
port="${VISION_LOCAL_PORT:-5801}"
[[ "$port" =~ ^[0-9]{2,5}$ ]] && ((10#$port > 0 && 10#$port < 65536)) || exit 2
if lsof -nP -iTCP:"$port" -sTCP:LISTEN >/dev/null; then
  echo "Port $port is busy. Close the existing tunnel or set VISION_LOCAL_PORT."
  exit 1
fi
url="http://127.0.0.1:$port/"
# Only open a tunnel owned by our own foreground ssh process.
(
  for n in {1..180}; do
    kill -0 "$$" 2>/dev/null || exit 0
    if lsof -nP -a -p "$$" -iTCP:"$port" -sTCP:LISTEN >/dev/null 2>&1 &&
       curl -q --max-time 1 --noproxy '*' -fsS "$url" >/dev/null 2>&1; then
      open "$url"
      exit 0
    fi
    sleep .5
  done
  echo "Still waiting for the dashboard. Check manage.sh status."
) &
exec ./manage.sh dashboard
