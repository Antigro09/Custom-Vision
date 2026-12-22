#!/bin/zsh
# Open the two read-only dashboards through localhost. No stored passwords.
set -eu
target=${KITBOT_SSH_TARGET:-}
known_as=${KITBOT_HOST_KEY_ALIAS:-}
if [[ -z "$target" ]]; then
    read -r 'target?Jetson login and address (user@hostname) > '
fi
if [[ ! "$target" =~ '^[A-Za-z0-9_][A-Za-z0-9_.-]*@[A-Za-z0-9][A-Za-z0-9_.-]*$' ]]; then
    print -u2 'Enter a login followed by @ and the Jetson hostname or IPv4 address.'
    exit 2
fi
opts=(-o StrictHostKeyChecking=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=12
      -o ServerAliveCountMax=3 -o ConnectTimeout=6 -o UpdateHostKeys=no)
if [[ -n "$known_as" ]]; then
    opts+=(-o "HostKeyAlias=$known_as")
fi
work=$(/usr/bin/mktemp -d /tmp/kitbot-view.XXXXXXXX)
control="$work/master"
cleanup() {
    /usr/bin/ssh -S "$control" -O exit "$target" >/dev/null 2>&1 || true
    /bin/rm -f "$work/state"
    /bin/rmdir "$work" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 1' HUP INT TERM
/usr/bin/ssh -fMN -S "$control" "${opts[@]}" \
    -L 127.0.0.1:16801:127.0.0.1:5801 \
    -L 127.0.0.1:16802:127.0.0.1:5802 "$target"
for port in 16801 16802; do
    url="http://127.0.0.1:$port"
    /usr/bin/curl --noproxy '*' -fsS --max-time 4 "$url/api/status" >"$work/state"
    if [[ $port == 16801 ]]; then
        /usr/bin/grep -q '"intake_objects"' "$work/state"
    else
        /usr/bin/grep -Eq '"shadow_only"[[:space:]]*:[[:space:]]*true' "$work/state"
    fi
    /bin/rm "$work/state"
    print "Ready  $url/"
    if [[ ${1:-} != --check ]]; then
        /usr/bin/open "$url/"
    fi
done
if [[ ${1:-} != --check ]]; then
    read -r 'answer?Leave this window open. Press Return to disconnect. '
fi
