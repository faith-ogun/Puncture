#!/usr/bin/env bash
# Boot the Puncture QNX image in Homebrew QEMU on the Mac, in software emulation (TCG).
# Adapted from github.com/evaaliya/qnx-macos-qemu (Apache-2.0), qemu-aarch64le/run.sh.
# HVF stops in gic_v3.c:966 on Apple Silicon, so TCG with cortex-a57 is used.
# Ports bind to 127.0.0.1 only: guest SSH on 2222, qconn on 8000.
set -euo pipefail
cd "$(dirname "$0")"
[[ -f output/ifs.bin && -f output/disk-qemu.vmdk ]] || { echo "error: build the image first" >&2; exit 1; }
exec qemu-system-aarch64 \
  -machine virt -cpu cortex-a57 -smp 2 -accel tcg -m 1G \
  -drive file=output/disk-qemu.vmdk,if=none,id=drv0 \
  -device virtio-blk-device,drive=drv0 \
  -netdev user,id=net0,hostfwd=tcp:127.0.0.1:2222-:22,hostfwd=tcp:127.0.0.1:8000-:8000 \
  -device virtio-net-device,netdev=net0,mac=52:54:00:b4:ae:64 \
  -pidfile output/qemu.pid -nographic -serial file:output/serial.log -monitor none \
  -kernel output/ifs.bin \
  -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-device,rng=rng0
