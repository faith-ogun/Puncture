#!/usr/bin/env bash
# Start the Puncture QNX guest in the background; the console goes to output/serial.log.
cd "$(dirname "$0")"
if [[ -f output/qemu.pid ]] && kill -0 "$(cat output/qemu.pid)" 2>/dev/null; then echo "QEMU is already running."; exit 0; fi
rm -f output/serial.log
nohup ./run.sh </dev/null >output/qemu-stdout.log 2>&1 &
echo "QEMU starting. Give QNX a minute or two, then run ./ssh.sh"
