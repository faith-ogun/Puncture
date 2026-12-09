#!/bin/sh
# Copy Puncture's QNX programs into the running QEMU guest and start or stop them.
#
#   scripts/qnx-deploy.sh push     copy qnx/build/* to /data/puncture/bin, and ai/models/planner.model
#                                  to /data/puncture/model, on the guest
#   scripts/qnx-deploy.sh start    ask SLM to start Puncture's programs: rm_force, rm_needle, the guard
#                                  and the AI planner, in that order (logs in /data/puncture/log)
#   scripts/qnx-deploy.sh stop     ask SLM to stop them (a stop asked for is not restarted)
#   scripts/qnx-deploy.sh restart  stop and start them, for example after a push
#   scripts/qnx-deploy.sh planner off|on   stop or start only the AI planner (to run guardctl's
#                                  scripted planner instead)
#   scripts/qnx-deploy.sh status   show what SLM runs, the two devices and the guard's state
#   scripts/qnx-deploy.sh run CMD  run a command on the guest, with /data/puncture/bin on PATH
#   scripts/qnx-deploy.sh logs     print the four programs' logs
#   scripts/qnx-deploy.sh traces-clear       delete the guard's run traces on the guest
#   scripts/qnx-deploy.sh traces-pull DIR    copy the guard's run traces into DIR on the Mac
#
# The guest is reached with the target folder's ssh.sh (QNX_TARGET_DIR overrides it).
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
target=${QNX_TARGET_DIR:-$HOME/qnxprojects/targets/puncture-qemu-aarch64le}
guest() { "$target/ssh.sh" "$@"; }
dir=/data/puncture

case "${1:-}" in
push)
    guest "mkdir -p $dir/bin $dir/log $dir/model $dir/trace"
    for f in "$here"/qnx/build/rm_force "$here"/qnx/build/rm_needle "$here"/qnx/build/guard "$here"/qnx/build/guardctl \
             "$here"/qnx/build/planner "$here"/qnx/build/rm_smoke "$here"/qnx/build/secpol_probe; do
        name=$(basename "$f")
        # The running copy may be busy, so write beside it and rename over it.
        guest "cat > $dir/bin/$name.new && chmod 755 $dir/bin/$name.new && mv -f $dir/bin/$name.new $dir/bin/$name" < "$f"
        echo "pushed $name"
    done
    if [ -f "$here/ai/models/planner.model" ]; then
        guest "cat > $dir/model/planner.model.new && mv -f $dir/model/planner.model.new $dir/model/planner.model" \
            < "$here/ai/models/planner.model"
        echo "pushed planner.model"
    fi
    ;;
traces-clear)
    guest "rm -f $dir/trace/run-*.csv; ls $dir/trace | wc -l"
    ;;
traces-pull)
    dest=${2:?give a folder on the Mac}
    mkdir -p "$dest"
    guest "cd $dir/trace && tar cf - run-*.csv" | tar xf - -C "$dest"
    echo "$(ls "$dest" | wc -l | tr -d ' ') trace files in $dest"
    ;;
start)
    # SLM (System Launch and Monitor) owns the programs: see qnx/slm/puncture-slm.xml,
    # built into the boot image by scripts/qnx-image.sh. It starts them in order and
    # restarts any that die.
    guest "slmctl 'start puncture' >/dev/null; \
        for i in 1 2 3 4 5 6 7 8 9 10; do [ -e /dev/name/local/puncture_guard ] && break; sleep 0.5; done; \
        slmctl 'active -v' | grep puncture; ls /dev/force /dev/needle /dev/name/local/puncture_guard" < /dev/null
    ;;
stop)
    guest "slay -f guardctl 2>/dev/null; slmctl 'stop puncture' >/dev/null; sleep 0.5; ls /dev/force /dev/needle 2>&1 || true"
    ;;
restart)
    "$0" stop >/dev/null
    "$0" start
    ;;
planner)
    case "${2:-}" in
    off) guest "slmctl 'stop puncture-planner' >/dev/null; sleep 0.3; slmctl 'active' | grep -c puncture-planner || true" ;;
    on) guest "slay -f guardctl 2>/dev/null; slmctl 'start puncture-planner' >/dev/null; sleep 0.5; slmctl 'active -v' | grep puncture-planner" ;;
    *) echo "planner off|on" >&2; exit 2 ;;
    esac
    ;;
status)
    guest "slmctl 'active -v' | grep puncture; slmctl dead | grep puncture; cat /dev/needle; ls -l /dev/force /dev/needle; $dir/bin/guardctl status"
    ;;
run)
    shift
    guest "PATH=$dir/bin:\$PATH; $*"
    ;;
logs)
    guest "tail -n 40 $dir/log/rm_force.log $dir/log/rm_needle.log $dir/log/guard.log $dir/log/planner.log"
    ;;
*)
    sed -n '2,18p' "$0"
    exit 2
    ;;
esac
