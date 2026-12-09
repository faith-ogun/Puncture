#!/bin/sh
# Fault tests for the guard, against bridge/fake_rig.py.
#
# Each test starts a run, breaks something partway through, and checks what
# the guard (and, for the last two, rm_needle and the rig's cut-out) did.
#
#   planner_killed     the planner dies mid-approach: HOLD, then a new planner: the run finishes on the give
#   planner_hung       the planner stays alive but goes silent: HOLD, then the same
#   sensor_free_air    the force sensor unplugged before contact: HOLD, plugged back: finishes on the give
#   sensor_mid_press   the force sensor unplugged while pressing: STOP, labelled a sensor fault
#   force_paused       the force samples stop arriving: HOLD, then they resume: finishes on the give
#   guard_killed       the guard dies mid-approach: rm_needle stops the needle at once
#   guard_paused       the guard is frozen (SIGSTOP): the rig's cut-out halts the needle; on waking the guard
#                      reads the rig's state and records that the rig halted it
#
# Usage: RIG_PID=<fake_rig pid> RIG_LOG=<fake_rig output file> scripts/fault-tests.sh [test ...]
# The planner is guardctl's scripted stand-in unless PLANNER=planner (the AI).
# With no test names, all run in the order above. The guard, rm_force and
# rm_needle must be running on the guest (scripts/qnx-deploy.sh start).
set -u
here=$(cd "$(dirname "$0")/.." && pwd)
deploy="$here/scripts/qnx-deploy.sh"
: "${RIG_PID:?set RIG_PID to the process id of the fake rig}"
: "${RIG_LOG:?set RIG_LOG to the file the fake rig prints to}"

g() { "$deploy" run "$*" 2>/dev/null; }
status() { g guardctl status; }
first() { status | head -1; }
last_stop() { status | sed -n 's/^last stop: //p' | cut -d' ' -f1-3; }
state_of() { echo "$1" | sed -n 's/^state \([A-Z]*\).*/\1/p'; }
PLANNER=${PLANNER:-guardctl}
case "$PLANNER" in
planner) PLANNER_CMD="planner" ;;
*) PLANNER=guardctl; PLANNER_CMD="guardctl plan" ;;
esac
planner() { g "slay -f $PLANNER >/dev/null 2>&1; nohup $PLANNER_CMD $* > /data/puncture/log/plan.log 2>&1 < /dev/null &"; }
begin_run() { g "guardctl home >/dev/null 2>&1; sleep 0.5; guardctl arm | head -1"; }
mark() { wc -l < "$RIG_LOG"; }
rig_since() { tail -n +"$(($1 + 1))" "$RIG_LOG"; }
wait_stopped() {
    for _ in $(seq 1 30); do
        s=$(state_of "$(first)")
        [ "$s" = STOPPED ] && return 0
        sleep 0.3
    done
    return 1
}

pass=0
fail=0
report() {   # name, expected, got, ok(0/1)
    if [ "$4" = 0 ]; then
        pass=$((pass + 1)); echo "PASS $1: $3"
    else
        fail=$((fail + 1)); echo "FAIL $1: expected $2; got $3"
    fi
}

t_planner_killed() {
    planner
    begin_run >/dev/null
    sleep 0.4
    g "slay -f $PLANNER"
    sleep 0.4
    held=$(first)
    planner
    wait_stopped
    stop=$(last_stop)
    case "$held" in *"HOLD (hold bits 0x4)"*) h=0 ;; *) h=1 ;; esac
    [ "$h" = 0 ] && [ "$stop" = "the skin gave" ]
    report planner_killed "HOLD 0x4, then a stop on the give" "${held%%, run*}; then: $stop" $?
}

t_planner_hung() {
    planner -q 1500
    begin_run >/dev/null
    sleep 1.4
    held=$(first)
    planner
    wait_stopped
    stop=$(last_stop)
    case "$held" in *"HOLD (hold bits 0x4)"*) h=0 ;; *) h=1 ;; esac
    [ "$h" = 0 ] && [ "$stop" = "the skin gave" ]
    report planner_hung "HOLD 0x4, then a stop on the give" "${held%%, run*}; then: $stop" $?
}

t_sensor_free_air() {
    planner
    begin_run >/dev/null
    sleep 0.2
    kill -USR1 "$RIG_PID"
    sleep 0.6
    held=$(first)
    kill -USR1 "$RIG_PID"
    wait_stopped
    stop=$(last_stop)
    case "$held" in *"HOLD (hold bits 0x8)"*) h=0 ;; *) h=1 ;; esac
    [ "$h" = 0 ] && [ "$stop" = "the skin gave" ]
    report sensor_free_air "HOLD 0x8, then a stop on the give" "${held%%, run*}; then: $stop" $?
}

t_sensor_mid_press() {
    planner
    begin_run >/dev/null
    for _ in $(seq 1 20); do
        status | head -1 | grep -q "contact 1" && break
        sleep 0.2
    done
    sleep 0.5
    kill -USR1 "$RIG_PID"
    sleep 0.6
    s=$(first)
    stop=$(last_stop)
    kill -USR1 "$RIG_PID"
    [ "$(state_of "$s")" = STOPPED ] && [ "$stop" = "sensor fault" ]
    report sensor_mid_press "STOPPED, last stop: sensor fault" "$(state_of "$s"), last stop: $stop" $?
}

t_force_paused() {
    planner
    begin_run >/dev/null
    sleep 0.2
    kill -USR2 "$RIG_PID"
    sleep 0.6
    held=$(first)
    kill -USR2 "$RIG_PID"
    wait_stopped
    stop=$(last_stop)
    case "$held" in *"HOLD (hold bits 0x1)"*) h=0 ;; *) h=1 ;; esac
    [ "$h" = 0 ] && [ "$stop" = "the skin gave" ]
    report force_paused "HOLD 0x1, then a stop on the give" "${held%%, run*}; then: $stop" $?
}

t_guard_killed() {
    planner
    begin_run >/dev/null
    sleep 0.4
    m=$(mark)
    g "slay -f guard"
    sleep 0.6
    halt=$(rig_since "$m" | grep -m1 "HALT\|halt (" | sed 's/.*mm  //')
    "$deploy" start >/dev/null 2>&1
    sleep 1.5
    case "$halt" in "HALT (STOP from QNX)"*) ok=0 ;; *) ok=1 ;; esac
    report guard_killed "the rig halted by a STOP from rm_needle" "rig: ${halt:-no halt}" $ok
}

t_guard_paused() {
    planner
    begin_run >/dev/null
    sleep 0.4
    m=$(mark)
    g "slay -s SIGSTOP -f guard"
    sleep 1.0
    halt=$(rig_since "$m" | grep -m1 "HALT\|halt (" | sed 's/.*mm  //')
    g "slay -s SIGCONT -f guard"
    sleep 0.6
    stop=$(last_stop)
    case "$halt" in "HALT (CUT-OUT"*) ok=0 ;; *) ok=1 ;; esac
    [ "$ok" = 0 ] && [ "$stop" = "rig halted it" ]
    report guard_paused "the rig's cut-out halted it, and the guard recorded that" "rig: ${halt:-no halt}; guard: $stop" $?
}

tests=${*:-planner_killed planner_hung sensor_free_air sensor_mid_press force_paused guard_killed guard_paused}
for t in $tests; do
    "t_$t"
done
g "slay -f $PLANNER; guardctl stop >/dev/null; guardctl home >/dev/null"
echo "--- fault tests: $pass passed, $fail failed"
[ "$fail" = 0 ]
