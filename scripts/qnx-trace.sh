#!/bin/sh
# Capture a QNX kernel trace of Puncture during one scenario, and summarise it.
#
#   scripts/qnx-trace.sh <scenario> [out-dir]
#
# Scenarios:
#   run             one run with the AI planner, from arming to the stop
#   planner_killed  one run; the planner is killed partway through the approach
#   guard_killed    one run; the guard is killed partway through the approach
#   planner_probe   no run: a program running as the planner's security type tries /dev/needle
#                   (on the enforcing image the kernel refuses it; the trace shows the refusal)
#
# On the guest, QNX's tracelogger records the kernel's events (threads put on and off the CPU,
# messages, pulses, processes created and destroyed, security checks; kernel calls and
# interrupts are left out to keep the file small) into /dev/shmem/puncture.kev for a fixed
# time, while this script arms a run and, for a fault, kills a program partway through. The
# guard, the planner and rm_needle write their own decisions into the same trace as user events
# (codes 100, 200 and 300, see qnx/include/puncture_dev.h), so one file holds what Puncture
# decided next to what the kernel did.
#
# The .kev file is copied to the Mac, printed as text by traceprinter (in the qnx-build
# container) and summarised by scripts/trace_summary.py, which reports order and counts, not
# times: this QNX runs in software emulation on a Mac, so its timing describes the Mac.
#
# HOME raises the needle at 8 mm/s (firmware 2 and the fake rig): about 5.6 s from 45 mm on the
# rig, about 1 s on the fake rig. The script sends HOME and waits HOME_WAIT seconds (default 7)
# before it starts the trace, so the trace holds the run, not the rise. TRACE_SECONDS (default 8)
# covers a run on the fake rig; a run on the rig, with first touch about 33 mm down, needs about 14.
#
# Needs the fake rig (or the rig) connected and Puncture running under SLM. On the enforcing
# image tracelogger needs the trace ability, which the policy grants only once tracelogger has
# been recorded on the develop image (scripts/qnx-image.sh develop, then scripts/qnx-policy.sh).
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
target=${QNX_TARGET_DIR:-$HOME/qnxprojects/targets/puncture-qemu-aarch64le}
scenario=${1:?usage: scripts/qnx-trace.sh run|planner_killed|guard_killed|planner_probe [out-dir]}
out=${2:-$HOME/qnxprojects/traces/$(date +%Y%m%d-%H%M%S)-$scenario}
secs=${TRACE_SECONDS:-8}
home_wait=${HOME_WAIT:-7}
g() { "$target/ssh.sh" "PATH=/data/puncture/bin:\$PATH; $*" < /dev/null; }
# Arm a run; the guard refuses while force samples are not yet flowing (just after a restart) or
# the needle is still rising, so try again for up to 5 s. A refusal stays in the trace as the
# guard's own event.
arm() {
    for _ in 1 2 3 4 5 6 7 8 9 10; do
        a=$(g "guardctl arm 2>&1 | head -1") || true
        echo "$a"
        case "$a" in "arm: done"*) return 0 ;; *) sleep 0.5 ;; esac
    done
}

case "$scenario" in run|planner_killed|guard_killed|planner_probe) ;; *)
    echo "unknown scenario: $scenario" >&2; exit 2 ;; esac
mkdir -p "$out"

# On the develop image the probe would be allowed, and secpolgenerate would record the planner's
# type connecting to /dev/needle: the very rule the policy must not contain.
if [ "$scenario" = planner_probe ] && g "test -e /dev/secpolgenerate/policy"; then
    echo "planner_probe runs only on the enforcing image (scripts/qnx-image.sh secure)" >&2; exit 2
fi

# Clear the run, let HOME raise the needle, and start the trace.
if [ "$scenario" != planner_probe ]; then
    g "guardctl home >/dev/null 2>&1" || true
    sleep "$home_wait"
fi
g "rm -f /dev/shmem/puncture.kev /dev/shmem/puncture-trace.log
   nohup sh -c 'tracelogger -a -n0 -s $secs -F1 -F2 -A SCENARIO=$scenario -f /dev/shmem/puncture.kev; echo exit \$?' \
       > /dev/shmem/puncture-trace.log 2>&1 < /dev/null &"
sleep 1

case "$scenario" in
run)
    arm ;;
planner_killed)
    arm; sleep 1.0; g "slay -f planner" || true ;;
guard_killed)
    arm; sleep 1.0; g "slay -f guard" || true ;;
planner_probe)
    g "on -T puncture_planner_t /data/puncture/bin/secpol_probe" || true ;;
esac

# Wait for tracelogger to finish.
for _ in $(seq 1 $((secs + 20))); do
    g "grep -q '^exit' /dev/shmem/puncture-trace.log" 2>/dev/null && break
    sleep 1
done
g "cat /dev/shmem/puncture-trace.log"
[ "$scenario" = planner_probe ] || g "guardctl status | head -2"

g "cat /dev/shmem/puncture.kev" > "$out/$scenario.kev"
echo "trace: $out/$scenario.kev ($(wc -c < "$out/$scenario.kev" | tr -d ' ') bytes)"

# Print it with traceprinter inside the container. The file is streamed into the container's
# own /tmp: its view of the Mac's folders has served stale copies of new files before.
docker exec -i qnx-build sh -c 'cat > /tmp/puncture.kev' < "$out/$scenario.kev"
docker exec qnx-build bash -lc 'source "$HOME/qnx800/qnxsdp-env.sh" >/dev/null; traceprinter -f /tmp/puncture.kev' \
    > "$out/$scenario.txt"
echo "text:  $out/$scenario.txt ($(wc -l < "$out/$scenario.txt" | tr -d ' ') lines)"

python3 "$here/scripts/trace_summary.py" "$out/$scenario.txt" | tee "$out/$scenario-summary.txt"
