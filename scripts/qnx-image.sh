#!/bin/sh
# Rebuild the QNX image with Puncture's SLM configuration, boot it, and put Puncture's files back.
#
#   scripts/qnx-image.sh
#
# Copies qnx/slm/puncture-slm.xml into the image builder's local/snippets/slm.custom and
# runs QNX's mkqnximage inside the qnx-build container, with the options the image was
# first built with. This image uses full-size partitions, so the builder rebuilds every
# partition: the data partition comes back empty, which wipes /data/puncture and secpol's
# record, and the guest gets new SSH host keys. So the script then clears the old host
# key, boots QNX, pushes Puncture's programs and model again (scripts/qnx-deploy.sh push)
# and asks SLM to start them.
#
# The previous boot image and disk are kept in <target>/prev/ and put back if the build
# fails. The image stays on this Mac (QNX licence 4.6(g)); nothing here is committed.
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
target=${QNX_TARGET_DIR:-$HOME/qnxprojects/targets/puncture-qemu-aarch64le}
inside="/home/$(id -un)${target#"$HOME"}"
out="$target/output"

cp "$here/qnx/slm/puncture-slm.xml" "$target/local/snippets/slm.custom"
echo "copied the SLM configuration into $target/local/snippets/slm.custom"

pid=$(cat "$out/qemu.pid" 2>/dev/null || true)
"$target/stop.sh" >/dev/null 2>&1 || true
for _ in $(seq 1 40); do
    [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null || break
    sleep 0.5
done

mkdir -p "$target/prev"
cp -p "$out/ifs.bin" "$out/disk-qemu" "$out/disk-qemu.vmdk" "$target/prev/"

if ! docker exec qnx-build bash -lc '
  source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null
  cd "$1" && env LC_ALL=C mkqnximage --type=qemu --arch=aarch64le --hostname=puncture --noprompt \
      --ssh-ident="$HOME/.ssh/id_ed25519_qnx.pub" --secpol=develop --slm=yes --build
' image-wrapper "$inside"; then
    cp -p "$target/prev/ifs.bin" "$target/prev/disk-qemu" "$target/prev/disk-qemu.vmdk" "$out/"
    echo "the image build failed; the previous boot image and disk were put back" >&2
    exit 1
fi
grep -q puncture-planner "$out/build/slm.cfg" && echo "the new image's slm.cfg lists Puncture's programs"

: > "$target/known_hosts"   # the builder made new host keys
"$target/start.sh"
up=0
for _ in $(seq 1 60); do
    "$target/ssh.sh" -o StrictHostKeyChecking=accept-new true < /dev/null >/dev/null 2>&1 && { up=1; break; }
    sleep 2
done
[ "$up" = 1 ] || { echo "QNX did not answer SSH within 120 s; see $out/serial.log" >&2; exit 1; }
echo "QNX is up (SSH answers)"

"$here/scripts/qnx-deploy.sh" push
"$here/scripts/qnx-deploy.sh" start
