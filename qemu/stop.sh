#!/usr/bin/env bash
# Stop the Puncture QNX guest started by run.sh.
cd "$(dirname "$0")"
if [[ -f output/qemu.pid ]] && kill "$(cat output/qemu.pid)" 2>/dev/null; then echo "QEMU stopped."; else echo "QEMU was not running."; fi
rm -f output/qemu.pid
