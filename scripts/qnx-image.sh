#!/bin/sh
# Rebuild the QNX image with Puncture's SLM configuration, boot it, and put Puncture's files back.
#
#   scripts/qnx-image.sh develop   security policies in recording mode: secpolgenerate notes what
#                                  each program uses and refuses nothing it has not been told to
#   scripts/qnx-image.sh secure    the policy from scripts/qnx-policy.sh is enforced: anything it
#                                  does not allow is refused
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
mode=${1:-develop}
case "$mode" in
develop) secpol="--secpol=develop --policy=none" ;;
secure)
    bin="$target/local/secpol/puncture-system.bin"
    [ -f "$bin" ] && ! [ "$target/local/secpol/puncture-system.policy" -nt "$bin" ] ||
        { echo "run scripts/qnx-policy.sh first" >&2; exit 2; }
    secpol="--secpol=secure --policy=$inside/local/secpol/puncture-system.policy" ;;
*) echo "usage: scripts/qnx-image.sh develop|secure" >&2; exit 2 ;;
esac

# The qnx-build container's view of the Mac's folders can keep serving the old contents of a
# file the Mac overwrites in place, so files it reads are written new and checked from inside.
same_in_container() {
    for _ in 1 2 3 4 5; do   # listing the folder refreshes the container's view
        [ "$(cksum < "$1")" = "$(docker exec qnx-build sh -c 'ls "${1%/*}" >/dev/null; cksum < "$1"' check \
            "/home/$(id -un)${1#"$HOME"}" 2>/dev/null)" ] && return 0
        sleep 1
    done
    echo "the container sees an old copy of $1" >&2; exit 1
}
rm -f "$target/local/snippets/slm.custom"
cp "$here/qnx/slm/puncture-slm.xml" "$target/local/snippets/slm.custom"
same_in_container "$target/local/snippets/slm.custom"
echo "copied the SLM configuration into $target/local/snippets/slm.custom"

pid=$(cat "$out/qemu.pid" 2>/dev/null || true)
"$target/stop.sh" >/dev/null 2>&1 || true
for _ in $(seq 1 40); do
    [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null || break
    sleep 0.5
done

mkdir -p "$target/prev"
cp -p "$out/ifs.bin" "$out/disk-qemu" "$out/disk-qemu.vmdk" "$target/prev/"

# mkqnximage recompiles the policy only when the image options change, so a changed policy
# at the same path would be left out. Put the compiled policy in the build directly.
if [ "$mode" = secure ]; then
    mkdir -p "$out/build"
    docker exec qnx-build sh -c 'rm -f "$2" && cp "$1" "$2"' copy \
        "$inside/local/secpol/puncture-system.bin" "$inside/output/build/secpol.bin"
    same_in_container "$out/build/secpol.bin"
    same_in_container "$bin"
fi

if ! docker exec qnx-build bash -lc '
  source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null
  cd "$1" && env LC_ALL=C mkqnximage --type=qemu --arch=aarch64le --hostname=puncture --noprompt \
      --ssh-ident="$HOME/.ssh/id_ed25519_qnx.pub" --slm=yes $2 --build
' image-wrapper "$inside" "$secpol"; then
    cp -p "$target/prev/ifs.bin" "$target/prev/disk-qemu" "$target/prev/disk-qemu.vmdk" "$out/"
    echo "the image build failed; the previous boot image and disk were put back" >&2
    exit 1
fi
grep -q puncture-planner "$out/build/slm.cfg" && echo "the new image ($mode) lists Puncture's programs in slm.cfg"

: > "$target/known_hosts"   # the builder made new host keys
"$target/start.sh"
up=0
for _ in $(seq 1 60); do
    "$target/ssh.sh" -o StrictHostKeyChecking=accept-new true < /dev/null >/dev/null 2>&1 && { up=1; break; }
    sleep 2
done
[ "$up" = 1 ] || { echo "QNX did not answer SSH within 120 s; see $out/serial.log" >&2; exit 1; }
echo "QNX is up (SSH answers)"
if [ "$mode" = secure ]; then
    want=$(cksum < "$bin" | cut -d' ' -f1)
    got=$("$target/ssh.sh" "cksum /proc/boot/secpol.bin" < /dev/null | cut -d' ' -f1)
    [ "$want" = "$got" ] || { echo "the guest's policy ($got) is not the one compiled ($want)" >&2; exit 1; }
    echo "the guest enforces $bin (cksum $want)"
fi

"$here/scripts/qnx-deploy.sh" push
"$here/scripts/qnx-deploy.sh" start
