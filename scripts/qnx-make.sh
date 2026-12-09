#!/bin/sh
# Build the QNX programs from the Mac: runs make inside the qnx-build container,
# where the QNX SDP 8.0 tools live. Extra arguments go to make (for example: clean).
# Output: qnx/build/. make decides from file times; if a change does not seem to take, pass -B.
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
# The container mounts the Mac home folder at the same path under /home/<user>.
inside="/home/$(id -un)${here#"$HOME"}/qnx"
exec docker exec qnx-build bash -lc '
  source /usr/local/qnx/env/bin/activate
  source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null
  cd "$1" && shift && make "$@"
' make-wrapper "$inside" "$@"
