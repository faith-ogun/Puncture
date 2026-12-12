# QEMU helper scripts

Copy these four scripts into the QNX target folder made by `mkqnximage` (for example
`~/qnxprojects/targets/puncture-qemu-aarch64le/`); the repository's `scripts/` find them there
(`QNX_TARGET_DIR` overrides the folder). They hold no QNX files.

- `run.sh` boots the image in Homebrew QEMU in software emulation (TCG). It is adapted from
  github.com/evaaliya/qnx-macos-qemu (`qemu-aarch64le/run.sh`), licensed under the Apache License 2.0
  (https://www.apache.org/licenses/LICENSE-2.0); changes: CPU, ports bound to 127.0.0.1, the disk and
  network devices, the pid file and the serial log.
- `start.sh`, `stop.sh` and `ssh.sh` start it in the background, stop it and log in (written for
  Puncture, MIT like the rest of the repository).
