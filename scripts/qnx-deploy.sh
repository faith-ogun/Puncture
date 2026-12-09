#!/bin/sh
# Copy Puncture's QNX programs into the running QEMU guest and start or stop them.
#
#   scripts/qnx-deploy.sh push     copy qnx/build/* to /data/puncture/bin on the guest
#   scripts/qnx-deploy.sh start    start rm_force, rm_needle and the guard (logs in /data/puncture/log)
#   scripts/qnx-deploy.sh stop     stop them
#   scripts/qnx-deploy.sh status   show the processes, the two devices and the guard's state
#   scripts/qnx-deploy.sh run CMD  run a command on the guest, with /data/puncture/bin on PATH
#   scripts/qnx-deploy.sh logs     print the resource managers' logs
#
# The guest is reached with the target folder's ssh.sh (QNX_TARGET_DIR overrides it).
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
target=${QNX_TARGET_DIR:-$HOME/qnxprojects/targets/puncture-qemu-aarch64le}
guest() { "$target/ssh.sh" "$@"; }
dir=/data/puncture

case "${1:-}" in
push)
    guest "mkdir -p $dir/bin $dir/log"
    for f in "$here"/qnx/build/rm_force "$here"/qnx/build/rm_needle "$here"/qnx/build/guard "$here"/qnx/build/guardctl "$here"/qnx/build/rm_smoke; do
        name=$(basename "$f")
        # The running copy may be busy, so write beside it and rename over it.
        guest "cat > $dir/bin/$name.new && chmod 755 $dir/bin/$name.new && mv -f $dir/bin/$name.new $dir/bin/$name" < "$f"
        echo "pushed $name"
    done
    ;;
start)
    # Each program is started detached, with every descriptor redirected, so the
    # SSH session can close while they keep running.
    guest "cd $dir || exit 1; \
        for p in rm_force rm_needle guard; do \
            if pidin -P \$p 2>/dev/null | grep -q \$p; then echo \"\$p already running\"; continue; fi; \
            nohup bin/\$p -v > log/\$p.log 2>&1 < /dev/null & \
        done; \
        sleep 1; ls -l /dev/force /dev/needle /dev/name/local/puncture_guard" < /dev/null
    ;;
stop)
    guest "slay -f guard 2>/dev/null; slay -f rm_force rm_needle 2>/dev/null; sleep 0.3; ls /dev/force /dev/needle 2>&1 || true"
    ;;
status)
    guest "pidin -p rm_force -p rm_needle -p guard -f aenp 2>/dev/null; cat /dev/needle; ls -l /dev/force /dev/needle; $dir/bin/guardctl status"
    ;;
run)
    shift
    guest "PATH=$dir/bin:\$PATH; $*"
    ;;
logs)
    guest "tail -n 40 $dir/log/rm_force.log $dir/log/rm_needle.log $dir/log/guard.log"
    ;;
*)
    sed -n '2,10p' "$0"
    exit 2
    ;;
esac
