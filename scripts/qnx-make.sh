#!/bin/sh
# Build the QNX programs from the Mac: runs make inside the qnx-build container,
# where the QNX SDP 8.0 tools live. Extra arguments go to make (for example: clean).
# Output: qnx/build/. make decides from file times; if a change does not seem to take, pass -B.
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
# The container mounts the Mac home folder at the same path under /home/<user>.
inside="/home/$(id -un)${here#"$HOME"}/qnx"

# The container's view of the Mac's folders has served old copies of files the Mac had
# overwritten (9 Dec 2026). Build only when it sees every source file as the Mac does;
# listing the folders refreshes its view.
sums='find . -path ./build -prune -o -type f \( -name "*.c" -o -name "*.h" -o -name Makefile -o -name "*.model" \) -print | LC_ALL=C sort | xargs cksum'
mac=$(cd "$here/qnx" && sh -c "$sums")
for _ in 1 2 3 4 5; do
    seen=$(docker exec qnx-build sh -c 'cd "$1" && ls -R . >/dev/null && sh -c "$2"' check "$inside" "$sums")
    [ "$mac" = "$seen" ] && break
    sleep 1
done
[ "$mac" = "$seen" ] || { echo "the qnx-build container sees old copies of these sources:" >&2
    printf '%s\n' "$mac" > "${TMPDIR:-/tmp}/qnx-make-mac.$$"; printf '%s\n' "$seen" | diff - "${TMPDIR:-/tmp}/qnx-make-mac.$$" >&2
    rm -f "${TMPDIR:-/tmp}/qnx-make-mac.$$"; exit 1; }

exec docker exec qnx-build bash -lc '
  source /usr/local/qnx/env/bin/activate
  source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null
  cd "$1" && shift && make "$@"
' make-wrapper "$inside" "$@"
