#!/bin/sh
# Fault tests for the guard, against bridge/fake_rig.py.
#
# Each test starts a run, breaks something partway through, and checks what
# the guard, rm_needle, the rig's cut-out and SLM did. A run that is not broken
# ends at the target depth past contact (the guard's normal stop).
#
#   planner_killed     the planner dies mid-approach: SLM starts a new one, and the run stops at the target depth
#   planner_hung       the planner stays alive but goes silent: the guard holds (SLM sees nothing wrong);
#                      when the planner wakes, the run stops at the target depth
#   sensor_free_air    the force sensor unplugged in free air: the resting load is 0 (1 kOhm divider), so the
#                      guard cannot tell an unplugged sensor from no load and carries on; plugged back in before
#                      contact, the run stops at the target depth. Left unplugged, the guard's reach rule (-R,
#                      57 mm by default) stops it as "no skin within reach" (host-tested in rules_test; a
#                      fault test for it here is still to write)
#   sensor_mid_press   the force sensor unplugged while pressing: STOP, signal lost after contact
#   force_paused       the force samples stop arriving: HOLD, then they resume: the run stops at the target depth
#   guard_killed       the guard dies mid-approach: rm_needle stops the needle at once; SLM restarts the
#                      guard and the planner; the guard comes back IDLE and the next run stops at the target depth
#   guard_paused       the guard is frozen (SIGSTOP): the rig's cut-out halts the needle; on waking the guard
#                      reads the rig's state and records that the rig halted it
#   force_killed       rm_force dies mid-approach: the needle stops; SLM restarts rm_force, the guard and
#                      the planner; the next run stops at the target depth
#   needle_killed      rm_needle dies mid-approach: the rig halts; SLM restarts rm_needle, the guard and the
#                      planner; the next run stops at the target depth
#   planner_crash_loop the planner is killed again and again: SLM stops restarting it, the guard holds the
#                      needle; once SLM is asked to start it again, the run stops at the target depth
#   planner_no_needle  the security policy: a program running as the planner's type (puncture_planner_t)
#                      is refused /dev/needle and may still read /dev/force and reach the guard
#                      (skipped on the develop image, where the policy is recorded, not enforced)
#
# Usage: RIG_PID=<fake_rig pid> RIG_LOG=<fake_rig output file> scripts/fault-tests.sh [test ...]
# The fake rig (or the simulator) should run with its default skin: the timings here assume first
# touch about 4 mm below the start (1 s at 80%).
# The planner is the AI, run by SLM (PLANNER=slm, the default), or guardctl's scripted stand-in
# (PLANNER=guardctl: SLM's planner is stopped for the tests and started again after).
# With no test names, all run in the order above (planner_crash_loop only with the AI).
# Puncture must be running under SLM on the guest (scripts/qnx-deploy.sh start).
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
pid_of() { g "slmctl 'active -v'" | awk -v c="$1" '$1 == c { print $NF }'; }
PLANNER=${PLANNER:-slm}
case "$PLANNER" in
guardctl)
    g "slmctl 'stop puncture-planner'" >/dev/null
    # the scripted stand-in, started afresh for each test
    planner() { g "slay -f guardctl >/dev/null 2>&1; nohup guardctl plan $* > /data/puncture/log/plan.log 2>&1 < /dev/null &"; }
    ;;
*)
    PLANNER=slm
    # the AI planner belongs to SLM; if SLM has given up on it, say so and ask SLM to start it
    planner() {
        if [ -z "$(pid_of puncture-planner)" ]; then
            echo "  (the planner was not running; asked SLM to start it)"
            g "slmctl 'start puncture-planner'" >/dev/null; sleep 1
        fi
    }
    ;;
esac
# wait until SLM has brought the guard back and it is IDLE
wait_back() {
    for _ in $(seq 1 40); do
        [ "$(state_of "$(first)")" = IDLE ] && return 0
        sleep 0.5
    done
    return 1
}
# Arm a run. The guard refuses an arm until the rig reports the needle at its start and the
# resting load is measured (it sends HOME again when a HOME was lost on a real serial link), so
# the arm is retried, for up to 12 s: HOME raises the needle at 8 mm/s (firmware 2 and the fake
# rig), about 5.6 s from 45 mm. Prints the guard's last reply.
begin_run() {
    g "guardctl home >/dev/null 2>&1; sleep 0.5"
    end=$(($(date +%s) + 12))
    while :; do
        r=$(g "guardctl arm | head -1")
        case "$r" in "arm: done"*) break ;; esac
        [ "$(date +%s)" -ge "$end" ] && break
        sleep 0.3
    done
    echo "$r"
}
mark() { wc -l < "$RIG_LOG"; }
rig_since() { tail -n +"$(($1 + 1))" "$RIG_LOG"; }
# up to 30 s: a run with the AI planner slows to 10% over the last 1.2 mm before the target
wait_stopped() {
    end=$(($(date +%s) + 30))
    while [ "$(date +%s)" -lt "$end" ]; do
        s=$(state_of "$(first)")
        [ "$s" = STOPPED ] && return 0
        sleep 0.3
    done
    return 1
}
TARGET="target depth reached"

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
    if [ "$PLANNER" = slm ]; then
        p1=$(pid_of puncture-planner)
        begin_run >/dev/null
        sleep 0.4
        g "slay -f planner"
        wait_stopped
        stop=$(last_stop)
        p2=$(pid_of puncture-planner)
        [ -n "$p2" ] && [ "$p2" != "$p1" ] && [ "$stop" = "$TARGET" ]
        report planner_killed "SLM starts a new planner, then a stop at the target depth" \
            "planner pid $p1, then ${p2:-none}; then: $stop" $?
        return
    fi
    begin_run >/dev/null
    sleep 0.4
    g "slay -f guardctl"
    sleep 0.4
    held=$(first)
    planner
    wait_stopped
    stop=$(last_stop)
    case "$held" in *"HOLD (hold bits 0x4)"*) h=0 ;; *) h=1 ;; esac
    [ "$h" = 0 ] && [ "$stop" = "$TARGET" ]
    report planner_killed "HOLD 0x4, then a stop at the target depth" "${held%%, run*}; then: $stop" $?
}

t_planner_hung() {
    if [ "$PLANNER" = slm ]; then
        planner
        p1=$(pid_of puncture-planner)
        begin_run >/dev/null
        sleep 0.4
        g "slay -s SIGSTOP -f planner"
        sleep 0.8
        held=$(first)
        g "slay -s SIGCONT -f planner"
        wait_stopped
        stop=$(last_stop)
        p2=$(pid_of puncture-planner)
        case "$held" in *"HOLD (hold bits 0x4)"*) h=0 ;; *) h=1 ;; esac
        [ "$h" = 0 ] && [ "$stop" = "$TARGET" ] && [ "$p2" = "$p1" ]
        report planner_hung "HOLD 0x4, the same planner wakes, then a stop at the target depth" \
            "${held%%, run*}; planner pid $p1, then ${p2:-none}; then: $stop" $?
        return
    fi
    planner -q 1500
    begin_run >/dev/null
    sleep 1.4
    held=$(first)
    planner
    wait_stopped
    stop=$(last_stop)
    case "$held" in *"HOLD (hold bits 0x4)"*) h=0 ;; *) h=1 ;; esac
    [ "$h" = 0 ] && [ "$stop" = "$TARGET" ]
    report planner_hung "HOLD 0x4, then a stop at the target depth" "${held%%, run*}; then: $stop" $?
}

t_sensor_free_air() {
    planner
    armed=$(begin_run)
    kill -USR1 "$RIG_PID"
    sleep 0.1
    seen=$(first)
    kill -USR1 "$RIG_PID"
    wait_stopped
    stop=$(last_stop)
    # The resting load is 0, so the unplugged sensor reads like free air: the guard advances (no HOLD).
    case "$seen" in "state ADVANCE"*"contact 0"*) h=0 ;; *) h=1 ;; esac
    [ "$h" = 0 ] || seen="$seen [arm said: $armed; guard: $(status | sed -n 's/^last event: //p')]"
    [ "$h" = 0 ] && [ "$stop" = "$TARGET" ]
    report sensor_free_air "unplugged in free air reads like no load: ADVANCE (a known gap); plugged back, a stop at the target depth" \
        "${seen%%, run*}; then: $stop" $?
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
    [ "$(state_of "$s")" = STOPPED ] && [ "$stop" = "signal lost after" ]
    report sensor_mid_press "STOPPED, last stop: signal lost after contact" "$(state_of "$s"), last stop: $stop" $?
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
    [ "$h" = 0 ] && [ "$stop" = "$TARGET" ]
    report force_paused "HOLD 0x1, then a stop at the target depth" "${held%%, run*}; then: $stop" $?
}

t_guard_killed() {
    planner
    begin_run >/dev/null
    sleep 0.4
    m=$(mark)
    p1=$(pid_of puncture-guard)
    g "slay -f guard"
    sleep 0.6
    halt=$(rig_since "$m" | grep -m1 "HALT\|halt (" | sed 's/.*mm  //')
    wait_back; back=$?
    p2=$(pid_of puncture-guard)
    planner
    begin_run >/dev/null
    wait_stopped
    stop=$(last_stop)
    case "$halt" in "HALT (STOP from QNX)"*) ok=0 ;; *) ok=1 ;; esac
    [ "$ok" = 0 ] && [ "$back" = 0 ] && [ -n "$p2" ] && [ "$p2" != "$p1" ] && [ "$stop" = "$TARGET" ]
    report guard_killed "a STOP from rm_needle; SLM brings the guard back IDLE; the next run stops at the target depth" \
        "rig: ${halt:-no halt}; guard pid $p1, then ${p2:-none}, back IDLE: $([ "$back" = 0 ] && echo yes || echo no); next run: $stop" $?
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

# a device program dies mid-approach: the rig must halt, SLM must bring the chain back, and the next run must work
t_device_killed() {   # test name, SLM component, process name
    planner
    begin_run >/dev/null
    sleep 0.4
    m=$(mark)
    p1=$(pid_of "$2")
    g "slay -f $3"
    sleep 1.0
    halt=$(rig_since "$m" | grep -m1 "HALT\|halt (" | sed 's/.*mm  //')
    wait_back; back=$?
    p2=$(pid_of "$2")
    planner
    begin_run >/dev/null
    wait_stopped
    stop=$(last_stop)
    [ -n "$halt" ] && [ "$back" = 0 ] && [ -n "$p2" ] && [ "$p2" != "$p1" ] && [ "$stop" = "$TARGET" ]
    report "$1" "the rig halts; SLM brings $3 and the guard back; the next run stops at the target depth" \
        "rig: ${halt:-no halt}; $3 pid $p1, then ${p2:-none}, guard back IDLE: $([ "$back" = 0 ] && echo yes || echo no); next run: $stop" $?
}
t_force_killed() { t_device_killed force_killed puncture-force rm_force; }
t_needle_killed() { t_device_killed needle_killed puncture-needle rm_needle; }

t_planner_crash_loop() {
    [ "$PLANNER" = slm ] || return 0
    planner
    kills=0
    for _ in 1 2 3 4 5 6; do
        p=$(pid_of puncture-planner)
        [ -z "$p" ] && break
        g "slay -f planner"
        kills=$((kills + 1))
        sleep 2
    done
    dead=$(g "slmctl dead" | grep -c puncture-planner)
    begin_run >/dev/null
    sleep 1.0
    held=$(first)
    g "slmctl 'start puncture-planner'" >/dev/null
    wait_stopped
    stop=$(last_stop)
    case "$held" in *"HOLD (hold bits 0x4)"*"speed 0 "*) h=0 ;; *) h=1 ;; esac
    [ "$dead" -ge 1 ] && [ "$h" = 0 ] && [ "$stop" = "$TARGET" ]
    report planner_crash_loop "SLM gives up on the planner; the guard holds at speed 0; started again, a stop at the target depth" \
        "SLM stopped restarting it after $kills kills (listed dead: $([ "$dead" -ge 1 ] && echo yes || echo no)); ${held%%, force*}; then: $stop" $?
}

t_planner_no_needle() {
    if g "test -e /dev/secpolgenerate/policy" && [ -n "$(g 'ls /dev/secpolgenerate/policy')" ]; then
        echo "SKIP planner_no_needle: this image records the policy (develop) and does not enforce it"
        return 0
    fi
    out=$(g "on -T puncture_planner_t /data/puncture/bin/secpol_probe")
    ptype=$(g "pidin -f an_" | awk '$2 ~ /\/planner$/ { print $3 }')
    w=$(echo "$out" | sed -n 's/^open \/dev\/needle to write *//p')
    r=$(echo "$out" | sed -n 's/^open \/dev\/needle to read *//p')
    f=$(echo "$out" | sed -n 's/^open \/dev\/force to read *//p')
    c=$(echo "$out" | sed -n 's/^connect to the guard *//p')
    case "$ptype" in puncture_planner*) ;; *) false ;; esac &&
        [ "$w" = "refused (Operation not permitted)" ] && [ "$r" = "refused (Operation not permitted)" ] &&
        [ "$f" = allowed ] && [ "$c" = allowed ]
    report planner_no_needle "the planner's type refused /dev/needle by the policy; /dev/force and the guard allowed" \
        "planner runs as ${ptype:-?}; /dev/needle write: $w; read: $r; /dev/force: $f; guard: $c" $?
}

tests=${*:-planner_killed planner_hung sensor_free_air sensor_mid_press force_paused guard_killed guard_paused force_killed needle_killed planner_crash_loop planner_no_needle}
for t in $tests; do
    "t_$t"
done
g "guardctl stop >/dev/null; guardctl home >/dev/null"
[ "$PLANNER" = guardctl ] && g "slay -f guardctl; slmctl 'start puncture-planner'" >/dev/null
echo "--- fault tests: $pass passed, $fail failed"
[ "$fail" = 0 ]
