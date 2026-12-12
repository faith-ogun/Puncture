#!/usr/bin/env python3
"""The live view: a screen for filming Puncture at work. It only reads.

    python3 bridge/live_view.py [LOG] [--open]      then open http://127.0.0.1:8765/

It follows two sources and changes nothing:

  the rig     the bridge's log (bridge/bridge.py --log FILE): every force sample the Uno sent
              (the F lines, kept only when their check is valid, as QNX keeps them), every
              command QNX sent to the rig, and the rig's own comments (halt, home, resume).
              LOG defaults to the newest runs/*bridge*.log, and the view moves to a newer one
              if the bridge is started again with a new log.
  the guard   one ssh session to the QNX guest (the target folder's ssh.sh, as
              scripts/qnx-deploy.sh reaches it), running `guardctl status` every 0.25 s in a
              loop on the guest: the guard's state, the depth past contact, the target, the
              force ceiling, the speeds and why the last run stopped. One ssh process for the
              whole session, not one per reading, so the emulated guest carries one small loop.

The page, built to be filmed (16:9, readable from across a room), shows the force on the skin
over the last 20 s with the contact moment, the stop and the force ceiling marked, and the speed
the guard sent; the depth past contact against the target; the guard's state as a coloured badge
and, after a stop, the reason in words; and who decides: the QNX guard, 1 kHz, owns every stop,
and the AI planner sets the speed only. Nothing on it names a user, a path or a host.

It never opens the Uno's serial port, never sends a command to the rig or the guard (guardctl
status only asks), and never starts or stops a QNX program. Stopping the view (Ctrl-C) ends the
ssh session, and the loop on the guest ends with it.

Where the contact mark goes: the guard reports that it has touched (contact 1) but not when on
the Mac's clock, so the view puts the mark on the first sample of the run where the force,
averaged over 8 samples, clears the guard's resting load by 40 counts, which is the guard's own
contact rule (qnx/guard/detector.c; --contact-counts and --contact-smooth if the guard runs with
other -d or -n values). The mark appears only once the guard has reported contact. Depth, state,
target, ceiling and stop reasons are the guard's own numbers, never worked out here.

Standard library only. Demonstration model, not for clinical use.
"""

import argparse
import collections
import glob
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from fake_rig import checked  # noqa: E402  (the line check of qnx/include/puncture_dev.h)

RUNS = os.path.join(ROOT, "runs")
ASSETS = os.path.join(ROOT, "assets")
GUARDCTL = "/data/puncture/bin/guardctl"
DEFAULT_TARGET = os.path.join(os.path.expanduser("~"), "qnxprojects", "targets", "puncture-qemu-aarch64le")
BLOCK_END = "@@"          # the guest loop prints this after each status
KEEP_MS = 70000           # samples kept on the Mac side: a whole run (the guard ends one at 45 s)
BACKFILL_BYTES = 4 << 20  # on start, read this much of the log's end: about 90 s at 1 kHz

# rig_state bits (qnx/include/puncture_dev.h)
RIG_LATCHED, RIG_CUTOUT, RIG_MOVING, RIG_BUTTON, RIG_AT_START, RIG_RISING = 0x1, 0x2, 0x4, 0x8, 0x10, 0x20

# The guard's hold bits (qnx/include/puncture_guard.h), in words.
HOLD_WORDS = [(0x04, "no word from the AI planner"), (0x01, "no fresh force reading"),
              (0x02, "the force link to the rig is down"), (0x10, "the needle link to the rig is down"),
              (0x08, "force below the resting load: sensor unplugged?")]

# guardctl's stop names (guardctl.c, stop_name) that come after contact, so a depth goes with them.
AFTER_CONTACT = {"target depth reached", "obstruction", "signal lost after contact", "the layer gave"}

STOP_TONE = {"target depth reached": "green", "obstruction": "violet", "force ceiling": "red",
             "signal lost after contact": "amber", "operator": "blue", "run too long": "amber",
             "guard paused": "amber", "rig halted it": "red", "no skin within reach": "amber",
             "the layer gave": "violet"}
STOP_SHORT = {"target depth reached": "target depth reached", "obstruction": "obstruction",
              "force ceiling": "force ceiling", "signal lost after contact": "signal lost",
              "operator": "operator's stop", "run too long": "run too long", "guard paused": "guard paused",
              "rig halted it": "the rig halted it", "no skin within reach": "no skin within reach",
              "the layer gave": "the layer gave"}
RIG_HALT_SHORT = {"qnx": "STOP from QNX", "cutout": "rig's cut-out", "button": "stop button",
                  "ceiling": "rig's force ceiling", "limit": "travel limit", "other": "rig halted"}


# ---------- reading the lines ----------

def parse_log_line(text):
    """One line of the bridge's log, "<mac ms> <rig|rig#|qnx> <line>", as (t_ms, kind, data), or None.

    kind "F": (seq, rig_ms, force, piezo, state), state -1 if the rig sent none; only with a valid check
    kind "N": (seq, command, arg) sent by QNX to the rig; only with a valid check
    kind "#": a comment from the rig, without its "#"
    """
    parts = text.rstrip("\r\n").split(" ", 2)
    if len(parts) < 3:
        return None
    try:
        t = float(parts[0])
    except ValueError:
        return None
    direction, line = parts[1], parts[2]
    if direction == "rig":
        body = checked(line)
        if body is None or not body.startswith("F "):
            return None
        fields = body.split()
        if len(fields) not in (5, 6):
            return None
        try:
            values = [int(x) for x in fields[1:]]
        except ValueError:
            return None
        if len(values) == 4:
            values.append(-1)
        return t, "F", tuple(values)
    if direction == "qnx":
        body = checked(line)
        if body is None:
            return None
        fields = body.split()
        if len(fields) != 4 or fields[0] != "N":
            return None
        try:
            return t, "N", (int(fields[1]), fields[2], int(fields[3]))
        except ValueError:
            return None
    if direction == "rig#" and line.startswith("#"):
        return t, "#", line[1:].strip()
    return None


HALT_RE = re.compile(r"^halt: (.+) at (-?\d+(?:\.\d+)?) mm$")


def parse_comment(text):
    """The rig comments the view uses, as a dict, or None (bad lines, stats and the rest)."""
    m = HALT_RE.match(text)
    if m:
        why = m.group(1)
        by = ("qnx" if why.startswith("STOP from QNX") else "cutout" if why.startswith("CUT-OUT")
              else "button" if why.startswith("stop button") else "ceiling" if why.startswith("force ceiling")
              else "limit" if why.startswith("travel limit") else "other")
        return {"kind": "halt", "by": by, "why": why, "mm": float(m.group(2))}
    if text.startswith("home: raising"):
        return {"kind": "rising"}
    if text.startswith("home: needle raised"):
        return {"kind": "raised"}
    if text == "resume":
        return {"kind": "resume"}
    if text.startswith("puncture rig ready"):
        return {"kind": "ready"}
    return None


NUM = r"(-?(?:\d+(?:\.\d+)?|nan|inf))"
STATUS_1 = re.compile(r"^state (\w+)(?: \(hold bits 0x([0-9a-fA-F]+)\))?, run (\d+), speed (-?\d+) \(proposed (-?\d+)\), "
                      r"force (-?\d+), smoothed " + NUM + r", resting " + NUM + r", peak " + NUM + r", contact (\d+)")
STATUS_2 = re.compile(r"^depth " + NUM + r" mm past contact \(target " + NUM + r"\), slope " + NUM +
                      r" counts/mm; force ceiling (-?\d+)")
STATUS_3 = re.compile(r"^last stop: (.+?)(?: \(fell from .*\))?$")


def parse_status(lines):
    """The text of one `guardctl status` (guardctl.c, print_status) as a dict.

    Only the lines the view shows are read; the diagnostics line (timings on this emulated
    machine, not for publishing) is never parsed or shown. If guardctl could not reach the
    guard, the dict holds "error"."""
    out = {}
    for line in lines:
        line = line.rstrip("\r\n")
        m = STATUS_1.match(line)
        if m:
            out.update(state=m.group(1), hold=int(m.group(2), 16) if m.group(2) else 0, run=int(m.group(3)),
                       speed=int(m.group(4)), proposed=int(m.group(5)), force=int(m.group(6)),
                       smoothed=float(m.group(7)), resting=float(m.group(8)), peak=float(m.group(9)),
                       contact=int(m.group(10)))
            continue
        m = STATUS_2.match(line)
        if m:
            out.update(depth=float(m.group(1)), target=float(m.group(2)), slope=float(m.group(3)),
                       ceiling=int(m.group(4)))
            continue
        m = STATUS_3.match(line)
        if m:
            out["last_stop"] = m.group(1)
            continue
        if line.startswith("guardctl:"):
            out["error"] = "the guard is not running" if "cannot reach the guard" in line else "guardctl failed"
    if "state" not in out and "error" not in out:
        out["error"] = "no status"
    return out


def hold_words(bits):
    words = [w for b, w in HOLD_WORDS if bits & b]
    return words or ["a fault"]


def rig_words(state):
    """What the rig says it is doing, from its rig_state bits."""
    if state is None or state < 0:
        return "no state"
    if state & RIG_RISING:
        return "needle rising to its start"
    if state & RIG_MOVING:
        return "needle advancing"
    if state & RIG_LATCHED:
        if state & RIG_CUTOUT:
            return "halted by its own cut-out"
        if state & RIG_BUTTON:
            return "halted by its stop button"
        if state & RIG_AT_START:
            return "needle at its start"
        return "needle halted"
    return "needle held still"


def newest_bridge_log():
    logs = glob.glob(os.path.join(RUNS, "*bridge*.log"))
    return max(logs, key=os.path.getmtime) if logs else None


# ---------- what the page shows ----------

class View:
    """Everything the page shows, fed by the log follower and the guard session."""

    def __init__(self, window_s, contact_counts, contact_smooth, guard_on):
        self.lock = threading.Lock()
        self.window_ms = window_s * 1000.0
        self.contact_counts = contact_counts
        self.contact_smooth = max(1, contact_smooth)
        self.gen = 0
        self.samples = collections.deque()      # (no, t, force, state)
        self.sample_no = 0
        self.speeds = collections.deque()       # (no, t, speed): changes only
        self.speed_no = 0
        self.speed = None
        self.moving_cmd = False                 # the last command from QNX was SPEED
        self.marks = []                         # dicts: t, kind, label, tone, run
        self.events = collections.deque(maxlen=20)
        self.last_t = None
        self.wall_offset = None                 # wall clock (s) minus log time (s)
        self.last_line_wall = None
        self.rig_state = None
        self.rig_force = None
        self.log_name = None
        self.log_note = "starting"
        # the guard
        self.guard_on = guard_on
        self.guard = None
        self.guard_wall = None
        self.guard_mode = "starting" if guard_on else "off"
        self.guard_readings = 0
        self.last_result = None
        self.ended_run = None
        self.contact_runs = set()

    # -- helpers (lock held) --
    def _reset(self):
        self.gen += 1
        self.samples.clear()
        self.speeds.clear()
        self.marks = []
        self.speed = None
        self.moving_cmd = False
        self.last_t = None
        self.contact_runs = set()

    def _event(self, t, text, tone):
        wall = time.time() if t is None or self.wall_offset is None else self.wall_offset + t / 1000.0
        self.events.append({"wall": wall, "text": text, "tone": tone})

    def _mark(self, t, kind, label, tone, run=None, **extra):
        m = {"t": t, "kind": kind, "label": label, "tone": tone, "run": run}
        m.update(extra)
        self.marks.append(m)
        return m

    def _trim(self):
        if self.last_t is None:
            return
        old = self.last_t - KEEP_MS
        while self.samples and self.samples[0][1] < old:
            self.samples.popleft()
        while len(self.speeds) > 1 and self.speeds[1][1] < old:
            self.speeds.popleft()
        self.marks = [m for m in self.marks if m["t"] >= old]

    # -- the rig side --
    def set_log(self, name, note):
        with self.lock:
            if name != self.log_name and self.log_name is not None:
                self._reset()
            self.log_name, self.log_note = name, note

    def ingest(self, items, end_t=None, end_wall=None):
        """Parsed log lines, oldest first. end_t is the log time of the newest line and end_wall the
        wall clock then (default now; on first reading, the log's own modification time, so a log
        the bridge stopped writing a while ago keeps its real times)."""
        now = time.time()
        with self.lock:
            if end_t is None and items:
                end_t = items[-1][0]
            if end_t is not None:
                self.wall_offset = (end_wall or now) - end_t / 1000.0
            for t, kind, data in items:
                if self.last_t is not None and t < self.last_t - 2000.0:
                    self._reset()   # the bridge started again and appends to the same log
                    self._event(None, "Bridge restarted", "blue")
                if self.last_t is None or t > self.last_t:
                    self.last_t = t
                if kind == "F":
                    self.sample_no += 1
                    self.samples.append((self.sample_no, t, data[2], data[4]))
                    self.rig_force, self.rig_state = data[2], data[4]
                elif kind == "N":
                    self._command(t, data[1], data[2])
                elif kind == "#":
                    self._comment(t, parse_comment(data))
            if items:
                self.last_line_wall = min(now, end_wall or now)
            self._trim()

    def _command(self, t, cmd, arg):
        speed = self.speed
        if cmd == "SPEED":
            speed = arg
        elif cmd in ("STOP", "HOME"):
            speed = 0
        if speed != self.speed:
            self.speed = speed
            self.speed_no += 1
            self.speeds.append((self.speed_no, t, speed))
        if cmd == "STOP" and self.moving_cmd:
            self._stop_mark(t, "STOP from QNX", "qnx")
        if cmd == "RESUME":
            recent = [m for m in self.marks if m["kind"] == "run" and t - m["t"] < 5000]
            if not recent:
                self._mark(t, "run", "run starts", "muted", run=None)
        if cmd in ("SPEED", "STOP", "HOME", "RESUME"):
            self.moving_cmd = cmd == "SPEED"

    def _stop_mark(self, t, rig_text, source):
        for m in reversed(self.marks):
            if m["kind"] == "stop" and abs(t - m["t"]) < 1500:
                return m
        guard = self.guard if self.guard_mode == "ok" else None
        label = "stop: " + (RIG_HALT_SHORT.get(source, rig_text))
        return self._mark(t, "stop", label, "red" if source in ("cutout", "button", "ceiling", "limit") else "ink",
                          run=guard.get("run") if guard else None, reason=None)

    def _comment(self, t, c):
        if c is None:
            return
        if c["kind"] == "halt":
            m = self._stop_mark(t, c["why"], c["by"])
            m["rig_mm"] = c["mm"]
            if c["by"] == "qnx":
                self._event(t, f"Rig halts the needle on QNX's STOP, {c['mm']:.1f} mm below its start", "ink")
            elif c["by"] == "cutout":
                self._event(t, "Rig's own cut-out: no word from QNX for 150 ms", "red")
            elif c["by"] == "button":
                self._event(t, "Rig's stop button pressed", "red")
            else:
                self._event(t, f"Rig halts the needle: {c['why']}", "red")
        elif c["kind"] == "rising":
            self._event(t, "Needle rising to its start", "blue")
        elif c["kind"] == "raised":
            self._event(t, "Needle back at its start", "blue")
        elif c["kind"] == "ready":
            self._event(t, "Rig started: needle latched until QNX resumes it", "blue")

    # -- the guard side --
    def guard_down(self, mode):
        with self.lock:
            if self.guard_mode != mode:
                self.guard_mode = mode
                if mode == "down":
                    self._event(None, "QNX guard not reachable", "red")

    def guard_status(self, st):
        """One `guardctl status`. Runs are followed from the changes between readings. The guard
        is STOPPED only until HOME, which `guardctl runs` and the planner send within about 20 ms,
        so a reading every 0.25 s usually goes from ADVANCE straight to IDLE: that is the end of
        a run too, and IDLE still holds the run's last stop and its depth."""
        with self.lock:
            self.guard_wall = time.time()
            self.guard_readings += 1
            if "error" in st:
                if self.guard_mode != "notrunning":
                    self._event(None, "QNX guard not running", "red")
                self.guard_mode = "notrunning"
                return
            first = self.guard is None
            prev = self.guard or {}
            self.guard, self.guard_mode = st, "ok"
            run, state = st["run"], st["state"]
            new_run = (not first) and run != prev.get("run") and run > 0
            if new_run:
                mark = None
                for m in reversed(self.marks):
                    if m["kind"] == "run":
                        if m["run"] is None:
                            m["run"], m["label"], mark = run, f"run {run}", m
                        break
                self._event(mark["t"] if mark else None, f"Run {run} armed: resting load {st['resting']:.0f}", "blue")
            if st["contact"] and run not in self.contact_runs and state in ("ADVANCE", "HOLD", "STOPPED"):
                self.contact_runs.add(run)
                mark = self._contact_mark(run, st["resting"])
                if not first:
                    self._event(mark["t"], "Contact: depth counts from here", "contact")
            if state == "HOLD" and prev.get("state") != "HOLD" and not first:
                self._event(None, "Holding the needle still: " + ", ".join(hold_words(st["hold"])), "amber")
            if state == "ADVANCE" and prev.get("state") == "HOLD" and not new_run:
                self._event(None, "Fault cleared: moving again", "blue")
            if state in ("STOPPED", "IDLE") and run > 0:
                reason = st.get("last_stop", "none")
                ended = (not first and self.ended_run != run and reason != "none"
                         and (prev.get("state") in ("ADVANCE", "HOLD") or new_run))
                if ended:
                    self.ended_run = run
                    touched = run in self.contact_runs or reason in AFTER_CONTACT or (
                        state == "STOPPED" and bool(st["contact"]))
                    if touched and run not in self.contact_runs:   # touched and stopped between two readings
                        self.contact_runs.add(run)
                        self._contact_mark(run, st["resting"])
                    mark = self._name_stop(run, reason)
                    self.last_result = {"run": run, "depth": st["depth"], "contact": touched, "stop": reason,
                                        "wall": time.time()}
                    where = f", {st['depth']:.2f} mm past contact" if touched else ", before contact"
                    self._event(mark["t"] if mark else None, f"Guard stopped run {run}: {reason}{where}",
                                STOP_TONE.get(reason, "ink"))
                elif self.last_result is None or self.last_result["run"] != run:
                    # started with the guard already stopped or idle: the result of a run not watched
                    self.ended_run = run
                    self.last_result = None if reason == "none" else {
                        "run": run, "depth": st["depth"], "stop": reason, "wall": None,
                        "contact": bool(st["contact"]) if state == "STOPPED" else None}

    def _name_stop(self, run, reason):
        """Put the guard's reason on the newest stop mark (it came from the log) and return it."""
        tone = STOP_TONE.get(reason, "ink")
        for m in reversed(self.marks):
            if m["kind"] == "stop":
                if self.last_t is not None and self.last_t - m["t"] > 8000:
                    break
                if m.get("reason") is None or m.get("run") == run:
                    m.update(reason=reason, label="stop: " + STOP_SHORT.get(reason, reason), tone=tone, run=run)
                    return m
                break
        if self.last_t is None:
            return None
        return self._mark(self.last_t, "stop", "stop: " + STOP_SHORT.get(reason, reason), tone, run=run,
                          reason=reason)

    def _contact_mark(self, run, resting):
        """Find the contact moment in the samples of this run by the guard's own rule; return the mark."""
        start = None
        for m in reversed(self.marks):
            if m["kind"] == "run":
                start = m["t"]
                break
        if start is None and self.last_t is not None:
            start = self.last_t - 46000.0
        threshold = resting + self.contact_counts
        n = self.contact_smooth
        ring = collections.deque(maxlen=n)
        total = 0.0
        for _, t, force, _state in self.samples:
            if start is not None and t < start:
                continue
            if len(ring) == n:
                total -= ring[0]
            ring.append(force)
            total += force
            if len(ring) == n and total / n >= threshold:
                return self._mark(t, "contact", "contact", "contact", run=run, force=round(total / n))
        # not in the samples held: mark it where the guard reported it
        return self._mark(self.last_t or 0.0, "contact", "contact", "contact", run=run, force=None)

    # -- for the page --
    def frame(self, cursor):
        """Everything newer than cursor (gen, sample_no, speed_no) for one connection."""
        with self.lock:
            gen, s_no, p_no = cursor
            reset = gen != self.gen
            if reset:
                floor = (self.last_t or 0) - self.window_ms - 3000
                samples = [(t, f, st) for no, t, f, st in self.samples if t >= floor]
                speeds = [(t, v) for no, t, v in self.speeds]
            else:
                samples = [(t, f, st) for no, t, f, st in self._newer(self.samples, s_no)]
                speeds = [(t, v) for no, t, v in self._newer(self.speeds, p_no)]
            cursor = (self.gen, self.sample_no, self.speed_no)
            now = time.time()
            floor = (self.last_t or 0) - self.window_ms - 5000
            marks = [{k: v for k, v in m.items()} for m in self.marks if m["t"] >= floor]
            rig_live = self.last_line_wall is not None and now - self.last_line_wall < 1.5
            guard_mode = self.guard_mode
            if guard_mode == "ok" and (self.guard_wall is None or now - self.guard_wall > 2.0):
                guard_mode = "noreply"
            last = None
            if self.last_result is not None:
                last = dict(self.last_result)
                wall = last.pop("wall")
                last["ended_ago"] = None if wall is None else round(now - wall, 1)
            g = None
            if self.guard is not None:
                g = dict(self.guard)
                g.pop("slope", None)
                g["hold_words"] = hold_words(g.get("hold", 0)) if g.get("state") == "HOLD" else []
            out = {
                "reset": reset, "s": [[round(t, 1), f, st] for t, f, st in samples],
                "sp": [[round(t, 1), v] for t, v in speeds], "marks": marks,
                "now_t": self.last_t, "window_ms": self.window_ms,
                "rig": {"live": rig_live, "note": self.log_note, "words": rig_words(self.rig_state),
                        "force": self.rig_force, "seen": self.last_t is not None,
                        "since": None if self.last_t is None or self.wall_offset is None
                        else self.wall_offset + self.last_t / 1000.0},
                "guard": {"mode": guard_mode, "status": g, "last": last, "readings": self.guard_readings,
                          "after_contact": sorted(AFTER_CONTACT)},
                "events": sorted(self.events, key=lambda e: e["wall"])[-3:][::-1],
            }
            return out, cursor

    @staticmethod
    def _newer(dq, no):
        """Items of a numbered deque with a number above no, newest last."""
        out = []
        for item in reversed(dq):
            if item[0] <= no:
                break
            out.append(item)
        out.reverse()
        return out


# ---------- the rig side: following the bridge's log ----------

class LogFollower(threading.Thread):
    def __init__(self, view, path, auto, stop):
        super().__init__(daemon=True)
        self.view, self.path, self.auto, self.stop = view, path, auto, stop

    def run(self):
        f, buf, pos = None, b"", 0
        last_check = 0.0
        while not self.stop.is_set():
            if f is None:
                if not self.path or not os.path.exists(self.path):
                    self.view.set_log(None, "no bridge log yet")
                    self.stop.wait(1.0)
                    if self.auto:
                        self.path = newest_bridge_log()
                    continue
                f = open(self.path, "rb")
                size = os.fstat(f.fileno()).st_size
                pos = max(0, size - BACKFILL_BYTES)
                f.seek(pos)
                data = f.read(size - pos)
                pos += len(data)
                if pos - len(data) > 0:   # started mid-line: drop the partial first line
                    data = data.split(b"\n", 1)[1] if b"\n" in data else b""
                self.view.set_log(os.path.basename(self.path), "following")
                lines, buf = self._split(data)
                items = [p for p in map(parse_log_line, lines) if p]
                self.view.ingest(items, end_t=items[-1][0] if items else None,
                                 end_wall=os.fstat(f.fileno()).st_mtime)
                continue
            data = f.read(1 << 20)
            if data:
                pos += len(data)
                lines, buf = self._split(buf + data)
                items = [p for p in map(parse_log_line, lines) if p]
                if items:
                    self.view.ingest(items)
                continue
            try:
                size = os.path.getsize(self.path)
            except OSError:
                size = -1
            if size < pos:   # the log was cut short or replaced: read it again from its start
                f.close()
                f, buf, pos = open(self.path, "rb"), b"", 0
                self.view.set_log(os.path.basename(self.path), "following")
                continue
            now = time.monotonic()
            if self.auto and now - last_check > 2.0:
                last_check = now
                newest = newest_bridge_log()
                if newest and newest != self.path and os.path.getmtime(newest) > os.path.getmtime(self.path):
                    f.close()
                    f, buf, self.path = None, b"", newest
                    self.view.set_log(None, "switching")
                    continue
            self.stop.wait(0.04)
        if f:
            f.close()

    @staticmethod
    def _split(data):
        if b"\n" not in data:
            return [], data
        whole, rest = data.rsplit(b"\n", 1)
        return [x.decode("utf-8", "replace") for x in whole.split(b"\n")], rest


# ---------- the guard side: one ssh session to the guest ----------

def guest_loop_command(every):
    """The shell loop run on the guest. It asks the guard for its status every `every` seconds.
    The loop runs in the background while `cat` waits on the session's input: when the view
    stops, or the link drops, that input ends, cat returns and the loop is killed."""
    return (f"(while :; do {GUARDCTL} status 2>&1; echo {BLOCK_END}; sleep {every:g}; done) & "
            f"cat >/dev/null; kill $! 2>/dev/null")


class GuardSession(threading.Thread):
    def __init__(self, view, cmd, stop):
        super().__init__(daemon=True)
        self.view, self.cmd, self.stop = view, cmd, stop
        self.proc = None
        self.last_error = ""

    def run(self):
        while not self.stop.is_set():
            try:
                self.proc = subprocess.Popen(self.cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                             stderr=subprocess.PIPE, start_new_session=True)
            except OSError as e:
                self.last_error = str(e)
                self.view.guard_down("down")
                self.stop.wait(3.0)
                continue
            threading.Thread(target=self._drain_errors, args=(self.proc,), daemon=True).start()
            block = []
            for raw in self.proc.stdout:
                line = raw.decode("utf-8", "replace").rstrip("\r\n")
                if line == BLOCK_END:
                    self.view.guard_status(parse_status(block))
                    block = []
                else:
                    block.append(line)
                    del block[:-30]
                if self.stop.is_set():
                    break
            self.end()
            if not self.stop.is_set():
                self.view.guard_down("down")
                self.stop.wait(3.0)

    def _drain_errors(self, proc):
        for raw in proc.stderr:
            text = raw.decode("utf-8", "replace").strip()
            if text:
                self.last_error = text

    def end(self):
        p = self.proc
        if p is None or p.poll() is not None:
            return
        try:
            p.stdin.close()   # the guest's cat sees the end of its input and stops the loop
        except OSError:
            pass
        try:
            p.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            p.terminate()
            try:
                p.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                p.kill()


# ---------- the web page ----------

def make_handler(view, stop, a):
    allowed = {f"127.0.0.1:{a.port}", f"localhost:{a.port}", f"[::1]:{a.port}", f"{a.bind}:{a.port}"}
    files = {"/logo.png": os.path.join(ASSETS, "puncture-logo.png"),
             "/mark.png": os.path.join(ASSETS, "puncture-mark.png")}

    class Handler(BaseHTTPRequestHandler):
        server_version = "PunctureLiveView/1"

        def log_message(self, fmt, *args):
            pass

        def reply(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if a.bind not in ("0.0.0.0", "::") and self.headers.get("Host", "") not in allowed:
                return self.reply(403, b"unknown host", "text/plain")
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                return self.reply(200, PAGE.encode(), "text/html; charset=utf-8")
            if path in files:
                with open(files[path], "rb") as f:
                    return self.reply(200, f.read(), "image/png")
            if path == "/stream":
                return self.stream()
            if path == "/favicon.ico":
                self.send_response(204)
                self.end_headers()
                return None
            return self.reply(404, b"not found", "text/plain")

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            cursor = (-1, 0, 0)
            try:
                while not stop.is_set():
                    frame, cursor = view.frame(cursor)
                    self.wfile.write(b"data: " + json.dumps(frame, separators=(",", ":")).encode() + b"\n\n")
                    self.wfile.flush()
                    stop.wait(0.1)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

    return Handler


PAGE = r"""<!DOCTYPE html>
<html lang="en-GB">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Puncture, live</title>
<link rel="icon" type="image/png" href="/mark.png">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Figtree:wght@400;500;600;700;800;900&display=swap" rel="stylesheet">
<style>
:root {
  --accent: #0045BB; --accent-ink: #00317F; --accent-tint: #E8EEFA;
  --bg: #f3f4fa; --card: #ffffff; --ink: #151a33; --muted: #5b6283; --line: #e2e5f1;
  --green: #16a34a; --green-tint: #e7f7ec; --amber: #d97706; --amber-tint: #fff3df;
  --blue: #2f6bea; --blue-tint: #e8f0ff; --red: #dc2626; --red-tint: #fdeaea;
  --violet: #7c3aed; --violet-tint: #f1ebff; --teal: #0f8a8f; --teal-tint: #e3f5f5;
  --grey-tint: #eef0f6;
  --shadow: 0 1px 2px rgba(20,26,51,.05), 0 8px 28px rgba(20,26,51,.07);
}
* { box-sizing: border-box; }
html, body { margin: 0; height: 100%; background: var(--bg); overflow: hidden; }
body { font-family: Figtree, system-ui, -apple-system, "Segoe UI", sans-serif; color: var(--ink); -webkit-font-smoothing: antialiased; }
.stage { position: absolute; left: 0; top: 0; width: 1920px; height: 1080px; transform-origin: 0 0;
  padding: 30px 44px 32px; display: grid; grid-template-rows: 92px minmax(0, 1fr) 150px; gap: 22px; }
svg.i { fill: none; stroke-width: 2.2; stroke-linecap: round; stroke-linejoin: round; }

header { display: flex; align-items: center; gap: 30px; min-width: 0; }
header img { height: 76px; width: auto; display: block; flex: none; }
.tag { border-left: 3px solid var(--line); padding-left: 28px; }
.tag b { display: block; font-size: 33px; font-weight: 800; letter-spacing: -0.01em; }
.tag span { display: block; font-size: 21px; color: var(--muted); font-weight: 600; margin-top: 2px; }
.chips { margin-left: auto; display: flex; gap: 14px; }
.chip { display: inline-flex; align-items: center; gap: 13px; padding: 13px 24px; border-radius: 999px; background: var(--card);
  border: 1.5px solid var(--line); font-size: 24px; font-weight: 700; box-shadow: var(--shadow); white-space: nowrap; }
.chip .dot { width: 16px; height: 16px; border-radius: 50%; background: #a4a9c3; flex: none; }
.chip.ok .dot { background: var(--green); box-shadow: 0 0 0 5px var(--green-tint); }
.chip.warn .dot { background: var(--amber); box-shadow: 0 0 0 5px var(--amber-tint); }
.chip.bad .dot { background: var(--red); box-shadow: 0 0 0 5px var(--red-tint); }
.chip .k { color: var(--muted); font-weight: 600; }

main, footer { display: grid; grid-template-columns: minmax(0, 1fr) 640px; gap: 22px; min-height: 0; }
.card { background: var(--card); border: 1.5px solid var(--line); border-radius: 26px; box-shadow: var(--shadow);
  padding: 22px 30px; min-width: 0; min-height: 0; }
.head { display: flex; align-items: center; gap: 16px; min-width: 0; }
.head h2 { margin: 0; font-size: 31px; font-weight: 800; letter-spacing: -0.01em; white-space: nowrap; }
.tile { width: 50px; height: 50px; border-radius: 15px; display: grid; place-items: center; flex: none; }
.tile svg { width: 28px; height: 28px; }
.t-accent { background: var(--accent-tint); } .t-accent svg { stroke: var(--accent); }
.t-teal { background: var(--teal-tint); } .t-teal svg { stroke: var(--teal); }
.t-violet { background: var(--violet-tint); } .t-violet svg { stroke: var(--violet); }
.t-blue { background: var(--blue-tint); } .t-blue svg { stroke: var(--blue); }
.t-green { background: var(--green-tint); } .t-green svg { stroke: var(--green); }

.chartcard { display: flex; flex-direction: column; }
.legend { display: flex; gap: 22px; font-size: 21px; font-weight: 600; color: var(--muted); margin-left: 8px; white-space: nowrap; }
.legend i { display: inline-block; width: 26px; height: 5px; border-radius: 3px; margin-right: 9px; vertical-align: middle; }
.forcenow { margin-left: auto; text-align: right; line-height: 1; white-space: nowrap; }
.forcenow b { font-size: 46px; font-weight: 900; font-variant-numeric: tabular-nums; color: var(--accent); }
.forcenow span { font-size: 21px; color: var(--muted); font-weight: 600; margin-right: 10px; }
.canvasbox { position: relative; flex: 1; min-height: 0; margin-top: 12px; }
canvas { position: absolute; left: 0; top: 0; width: 100%; height: 100%; display: block; }

.right { display: grid; grid-template-rows: minmax(0, 1.06fr) minmax(0, 1fr); gap: 22px; min-height: 0; }
.depth { display: flex; flex-direction: column; }
.runno { margin-left: auto; font-size: 23px; font-weight: 700; color: var(--muted); background: var(--grey-tint); padding: 6px 16px; border-radius: 999px; }
.big { display: flex; align-items: baseline; gap: 14px; margin-top: 10px; min-height: 140px; }
.num { font-size: 148px; font-weight: 900; letter-spacing: -0.04em; line-height: .95; font-variant-numeric: tabular-nums; }
.num.dim { color: #b4b9cf; }
.num.word { font-size: 70px; letter-spacing: -0.02em; line-height: 1.05; align-self: center; }
.unit { font-size: 50px; font-weight: 800; color: var(--muted); }
.note { font-size: 26px; color: var(--muted); font-weight: 600; margin-top: 4px; }
.note b { color: var(--ink); }
.bar { position: relative; height: 22px; border-radius: 11px; background: #eceef6; margin-top: auto; margin-bottom: 34px; }
.bar .fill { position: absolute; left: 0; top: 0; bottom: 0; border-radius: 11px; background: var(--accent); width: 0; }
.bar .tick { position: absolute; top: -9px; bottom: -9px; width: 5px; margin-left: -2px; border-radius: 3px; background: var(--ink); }
.bar .ticklabel { position: absolute; top: 33px; transform: translateX(-50%); font-size: 21px; font-weight: 700; white-space: nowrap; }

.state { display: flex; flex-direction: column; }
.badge { align-self: flex-start; display: inline-flex; align-items: center; gap: 18px; padding: 12px 32px 12px 26px; border-radius: 999px;
  font-size: 48px; font-weight: 900; letter-spacing: .05em; margin-top: 16px; }
.badge .dot { width: 24px; height: 24px; border-radius: 50%; background: currentColor; flex: none; }
.badge.pulse .dot { animation: pulse 1s ease-in-out infinite; }
@keyframes pulse { 0%, 100% { opacity: 1; transform: scale(1); } 50% { opacity: .35; transform: scale(.8); } }
.tone-blue { background: var(--blue-tint); color: var(--blue); }
.tone-green { background: var(--green-tint); color: var(--green); }
.tone-amber { background: var(--amber-tint); color: #b45309; }
.tone-red { background: var(--red-tint); color: var(--red); }
.tone-violet { background: var(--violet-tint); color: var(--violet); }
.tone-grey { background: var(--grey-tint); color: var(--muted); }
.tone-ink { background: var(--grey-tint); color: var(--ink); }
.reason { font-size: 38px; font-weight: 800; margin-top: 14px; line-height: 1.12; letter-spacing: -0.01em; }
.reasonsub { font-size: 24px; color: var(--muted); margin-top: 6px; font-weight: 600; line-height: 1.3; }
.facts { display: flex; gap: 12px; margin-top: auto; padding-top: 12px; flex-wrap: wrap; }
.fact { font-size: 22px; font-weight: 600; color: var(--muted); background: var(--grey-tint); border-radius: 12px; padding: 6px 14px; white-space: nowrap; }
.fact b { color: var(--ink); font-weight: 800; font-variant-numeric: tabular-nums; }

.events { display: flex; gap: 22px; align-items: center; }
.events ul { list-style: none; margin: 0; padding: 0; min-width: 0; flex: 1; }
.events li { font-size: 25px; line-height: 1.42; display: flex; align-items: center; gap: 16px; white-space: nowrap; min-width: 0; }
.events li .when { color: var(--muted); font-variant-numeric: tabular-nums; font-weight: 600; flex: none; font-size: 22px; }
.events li .ev { overflow: hidden; text-overflow: ellipsis; font-weight: 700; }
.events li:not(:first-child) .ev { font-weight: 600; color: #3a4060; }
.events li .d { width: 12px; height: 12px; border-radius: 50%; flex: none; }
.decides { display: flex; flex-direction: column; justify-content: center; gap: 14px; padding-top: 18px; padding-bottom: 18px; }
.drow { display: flex; align-items: center; gap: 16px; min-width: 0; }
.drow .tile { width: 44px; height: 44px; border-radius: 13px; }
.drow .tile svg { width: 25px; height: 25px; }
.drow b { font-size: 27px; font-weight: 800; white-space: nowrap; }
.drow span { font-size: 22px; color: var(--muted); font-weight: 600; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
</style>
</head>
<body>
<div class="stage" id="stage">
  <header>
    <img src="/logo.png" alt="Puncture">
    <div class="tag"><b>a needle that knows how deep it is</b><span>Live from the rig. Demonstration model, not for clinical use.</span></div>
    <div class="chips">
      <div class="chip" id="rigChip"><span class="dot"></span><span>Rig</span><span class="k" id="rigText">waiting</span></div>
      <div class="chip" id="guardChip"><span class="dot"></span><span>QNX guard</span><span class="k" id="guardText">waiting</span></div>
    </div>
  </header>

  <main>
    <section class="card chartcard">
      <div class="head">
        <span class="tile t-accent"><svg class="i" viewBox="0 0 24 24"><path d="M3 12h4l3-8 4 16 3-8h4"/></svg></span>
        <h2>Force on the skin</h2>
        <div class="legend">
          <span><i style="background:var(--accent)"></i>force</span>
          <span><i style="background:#64708f"></i>contact</span>
          <span><i style="background:repeating-linear-gradient(90deg,var(--red) 0 6px,transparent 6px 10px)"></i>force ceiling</span>
          <span><i style="background:var(--teal)"></i>speed sent</span>
        </div>
        <div class="forcenow"><span>force now</span><b id="forceNow">-</b></div>
      </div>
      <div class="canvasbox" id="box"><canvas id="chart"></canvas></div>
    </section>

    <div class="right">
      <section class="card depth">
        <div class="head">
          <span class="tile t-violet"><svg class="i" viewBox="0 0 24 24"><path d="M12 2v14"/><path d="M8 12l4 4 4-4"/><path d="M3 20h18"/><path d="M6 17v3M18 17v3"/></svg></span>
          <h2>Depth past contact</h2>
          <span class="runno" id="runNo" hidden></span>
        </div>
        <div class="big"><span class="num word dim" id="depthNum">Waiting</span><span class="unit" id="depthUnit" style="display:none">mm</span></div>
        <div class="note" id="depthNote">waiting for the guard</div>
        <div class="bar"><div class="fill" id="depthFill"></div><div class="tick" id="tick"></div><div class="ticklabel" id="tickLabel">target</div></div>
      </section>

      <section class="card state">
        <div class="head">
          <span class="tile t-blue"><svg class="i" viewBox="0 0 24 24"><path d="M12 3l8 3v6c0 4.5-3.4 8.3-8 9-4.6-.7-8-4.5-8-9V6z"/><path d="M9 12l2 2 4-4"/></svg></span>
          <h2>The guard</h2>
        </div>
        <div class="badge tone-grey" id="badge"><span class="dot"></span><span id="badgeText">WAITING</span></div>
        <div class="reason" id="reason"></div>
        <div class="reasonsub" id="reasonSub"></div>
        <div class="facts" id="facts"></div>
      </section>
    </div>
  </main>

  <footer>
    <section class="card events">
      <span class="tile t-teal"><svg class="i" viewBox="0 0 24 24"><circle cx="12" cy="12" r="9"/><path d="M12 7v5l3 2"/></svg></span>
      <ul id="events"></ul>
    </section>
    <section class="card decides">
      <div class="drow"><span class="tile t-green"><svg class="i" viewBox="0 0 24 24"><path d="M12 3l8 3v6c0 4.5-3.4 8.3-8 9-4.6-.7-8-4.5-8-9V6z"/></svg></span>
        <b>QNX guard, 1 kHz</b><span>owns every stop</span></div>
      <div class="drow"><span class="tile t-violet"><svg class="i" viewBox="0 0 24 24"><rect x="6" y="6" width="12" height="12" rx="2"/><path d="M9 2v4M15 2v4M9 18v4M15 18v4M2 9h4M2 15h4M18 9h4M18 15h4"/></svg></span>
        <b>AI planner: speed only</b><span>it can only ask</span></div>
    </section>
  </footer>
</div>

<script>
"use strict";
const $ = id => document.getElementById(id);
const W = 1920, H = 1080;
const C = { accent: "#0045BB", accentFill: "rgba(0,69,187,.13)", ink: "#151a33", muted: "#5b6283", line: "#e6e9f3",
  grid: "#eef0f6", red: "#dc2626", green: "#16a34a", amber: "#d97706", violet: "#7c3aed", teal: "#0f8a8f",
  tealFill: "rgba(15,138,143,.12)", blue: "#2f6bea", contact: "#64708f" };
const TONE = { green: C.green, red: C.red, amber: C.amber, violet: C.violet, blue: C.blue, ink: C.ink, muted: "#9aa0bb", contact: C.contact };
const REASON = {
  "target depth reached": ["Target depth reached", "the normal end of a run", "green"],
  "obstruction": ["Obstruction", "the force climbed faster than skin does", "violet"],
  "force ceiling": ["Force ceiling reached", "a reading reached the guard's limit", "red"],
  "signal lost after contact": ["Signal lost after contact", "the needle came out, or the sensor failed", "amber"],
  "operator": ["Stopped by the operator", "a STOP asked for by hand", "blue"],
  "run too long": ["Run went on too long", "the guard's run limit", "amber"],
  "guard paused": ["Guard paused too long", "too long to trust the run", "amber"],
  "rig halted it": ["The rig halted the needle", "its own cut-out or its stop button", "red"],
  "no skin within reach": ["No skin within reach", "no contact within the guard's reach", "amber"],
  "the layer gave": ["The layer gave", "seen by the give detector", "violet"],
};

let scale = 1;
function fit() {
  scale = Math.min(innerWidth / W, innerHeight / H);
  const x = (innerWidth - W * scale) / 2, y = (innerHeight - H * scale) / 2;
  $("stage").style.transform = `translate(${x}px, ${y}px) scale(${scale})`;
}
addEventListener("resize", fit);
fit();

// ---- data from the stream ----
let T = [], F = [], SP = [], marks = [], windowMs = 20000;
let lastT = null, offset = null, rigLive = false, rigSince = null, ceiling = null, lastFrame = 0;

function setText(id, text) { const el = $(id); if (el.textContent !== text) el.textContent = text; }
function setClass(el, cls) { if (el.className !== cls) el.className = cls; }

function apply(d) {
  lastFrame = performance.now();
  if (d.reset) { T = []; F = []; SP = []; offset = null; }
  for (const s of d.s) { T.push(s[0]); F.push(s[1]); }
  for (const p of d.sp) SP.push(p);
  marks = d.marks; windowMs = d.window_ms;
  if (d.now_t != null) {
    if (d.now_t !== lastT || offset == null) {
      const o = performance.now() - d.now_t;
      offset = (offset == null || Math.abs(o - offset) > 1500) ? o : offset * 0.9 + o * 0.1;
    }
    lastT = d.now_t;
  }
  // keep 3 s more than the window
  if (lastT != null) {
    const old = lastT - windowMs - 3000;
    let i = 0; while (i < T.length && T[i] < old) i++;
    if (i > 2000 || (i > 0 && i === T.length)) { T = T.slice(i); F = F.slice(i); }
    let j = 0; while (j + 1 < SP.length && SP[j + 1][0] < old) j++;
    if (j > 0) SP = SP.slice(j);
  }
  rigLive = d.rig.live; rigSince = d.rig.since;
  panels(d);
}

function fmtTime(wall) {
  const t = new Date(wall * 1000);
  return t.toLocaleTimeString("en-GB", { hour: "2-digit", minute: "2-digit", second: "2-digit" });
}

function panels(d) {
  const rig = d.rig, gd = d.guard, g = gd.status;
  // header chips
  const rc = $("rigChip");
  if (!rig.seen) { setClass(rc, "chip bad"); setText("rigText", "no bridge log"); }
  else if (!rig.live) { setClass(rc, "chip warn"); setText("rigText", "no samples"); }
  else { setClass(rc, "chip ok"); setText("rigText", rig.words); }
  const gc = $("guardChip");
  const gmode = gd.mode;
  const gtext = { ok: "connected", noreply: "no reply", down: "not reachable", notrunning: "not running", starting: "connecting", off: "not shown" }[gmode] || gmode;
  setClass(gc, "chip " + (gmode === "ok" ? "ok" : gmode === "noreply" || gmode === "starting" ? "warn" : "bad"));
  setText("guardText", gtext);
  setText("forceNow", rig.force == null ? "-" : String(rig.force));
  $("forceNow").style.color = rig.live ? "" : "#b4b9cf";

  // the guard's numbers
  const fresh = gmode === "ok" && g;
  if (g) ceiling = g.ceiling;
  const badge = $("badge"), num = $("depthNum");
  let badgeText = "WAITING", badgeTone = "grey", pulse = false, reason = "", sub = "";
  let depthText = "Waiting", depthCls = "num word dim", unit = false, note = "waiting for the guard", fill = 0, fillColour = C.accent, numColour = "";
  const target = g ? g.target : 5;
  if (g && g.run > 0) { $("runNo").hidden = false; setText("runNo", "run " + g.run); } else $("runNo").hidden = true;
  if (!fresh) {
    reason = gmode === "notrunning" ? "The guard is not running" : gmode === "off" ? "Guard not shown" : gmode === "starting" ? "Connecting to QNX" : "No word from QNX";
    sub = gmode === "notrunning" ? "without the guard, the rig's own cut-out stops the needle" : "";
    badgeText = gmode === "starting" ? "WAITING" : gmode === "off" ? "OFF" : "OFFLINE";
    badgeTone = gmode === "starting" || gmode === "off" ? "grey" : "red";
    depthText = "No reading"; note = "only the guard's own numbers are shown";
  } else if (g.state === "ADVANCE" || g.state === "HOLD") {
    if (g.state === "ADVANCE") { badgeText = "MOVING"; badgeTone = "blue"; pulse = true; }
    else { badgeText = "HOLDING"; badgeTone = "amber"; }
    if (g.state === "HOLD") { reason = "Needle held still"; sub = g.hold_words.join(", "); }
    else if (g.contact) { reason = "In the skin"; sub = "depth counts from contact"; }
    else { reason = "Finding the skin"; sub = "by touch: the force jumps at contact"; }
    if (g.contact) {
      depthText = g.depth.toFixed(2); depthCls = "num"; note = `past contact, target <b>${target.toFixed(2)} mm</b>`;
      fill = g.depth / target;
    } else {
      depthText = "No contact yet"; depthCls = "num word dim"; unit = false; note = "depth counts from first touch";
    }
  } else if (g.state === "STOPPED" || (g.state === "IDLE" && gd.last && gd.last.run === g.run && gd.last.ended_ago != null
             && (gd.last.ended_ago < 15 || rig.words === "needle rising to its start"))) {
    // a run that has just ended: the guard is STOPPED until HOME, then IDLE while the needle rises
    const last = g.state === "STOPPED" ? { stop: g.last_stop, depth: g.depth, contact: !!g.contact } : gd.last;
    const r = REASON[last.stop] || [last.stop, "", "ink"];
    badgeText = "STOPPED"; badgeTone = r[2]; reason = r[0]; sub = r[1];
    if (last.contact) {
      depthText = last.depth.toFixed(2); depthCls = "num"; note = `past contact, target <b>${target.toFixed(2)} mm</b>`;
      fill = last.depth / target; fillColour = TONE[r[2]] || C.accent; numColour = fillColour;
    } else { depthText = "No contact"; depthCls = "num word dim"; unit = false; note = "stopped before touching the skin"; }
  } else if (g.state === "IDLE") {
    badgeText = "READY"; badgeTone = "grey";
    reason = "Ready for the next run"; sub = "needle stopped and latched";
    const last = gd.last;
    if (last) {
      const r = REASON[last.stop] || [last.stop, "", "ink"];
      sub = `last run: ${r[0].toLowerCase()}`;
      const showDepth = last.contact === true || (last.contact === null && gd.after_contact.includes(last.stop));
      if (showDepth) {
        depthText = last.depth.toFixed(2); depthCls = "num dim"; note = `last run, target <b>${target.toFixed(2)} mm</b>`;
        fill = last.depth / target; fillColour = "#b4b9cf";
      } else { depthText = "No contact"; depthCls = "num word dim"; unit = false; note = "last run stopped before touching the skin"; }
    } else { depthText = "Ready"; depthCls = "num word dim"; unit = false; note = "depth counts from first touch"; }
  }
  setText("badgeText", badgeText);
  setClass(badge, "badge tone-" + badgeTone + (pulse ? " pulse" : ""));
  setText("reason", reason); setText("reasonSub", sub);
  setText("depthNum", depthText); setClass(num, depthCls);
  if (num.style.color !== numColour) num.style.color = numColour;
  $("depthUnit").style.display = unit ? "" : "none";
  if ($("depthNote").innerHTML !== note) $("depthNote").innerHTML = note;
  const span = target * 1.2;
  $("depthFill").style.width = Math.max(0, Math.min(1, fill * target / span)) * 100 + "%";
  $("depthFill").style.background = fillColour;
  $("tick").style.left = (target / span * 100) + "%";
  $("tickLabel").style.left = (target / span * 100) + "%";
  setText("tickLabel", `target ${target.toFixed(2)} mm`);
  // facts
  let facts = "";
  if (fresh) {
    facts += `<span class="fact">speed sent <b>${g.speed}%</b></span>`;
    facts += `<span class="fact">AI proposed <b>${g.proposed}%</b></span>`;
  }
  if ($("facts").innerHTML !== facts) $("facts").innerHTML = facts;
  // events
  let ev = d.events.length ? "" : `<li><span class="ev" style="color:var(--muted);font-weight:600">Runs, contacts and stops appear here as they happen</span></li>`;
  for (const e of d.events) {
    const col = TONE[e.tone] || C.ink;
    ev += `<li><span class="d" style="background:${col}"></span><span class="when">${fmtTime(e.wall)}</span><span class="ev">${esc(e.text)}</span></li>`;
  }
  if ($("events").innerHTML !== ev) $("events").innerHTML = ev;
}
function esc(s) { return String(s).replace(/[&<>"]/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c])); }

// ---- the chart ----
const cv = $("chart");
let ctx = cv.getContext("2d"), cw = 0, ch = 0;
function sizeCanvas() {
  const box = $("box");
  cw = box.clientWidth; ch = box.clientHeight;
  const k = scale * (devicePixelRatio || 1);
  const pw = Math.round(cw * k), ph = Math.round(ch * k);
  if (cv.width !== pw || cv.height !== ph) { cv.width = pw; cv.height = ph; }
  ctx.setTransform(pw / cw, 0, 0, ph / ch, 0, 0);
}

function pill(x, y, text, colour, align) {
  ctx.font = "700 22px Figtree, system-ui, sans-serif";
  const w = ctx.measureText(text).width + 26, h = 36;
  let left = align === "right" ? x - w : x;
  ctx.fillStyle = "#fff"; ctx.strokeStyle = colour; ctx.lineWidth = 2.5;
  ctx.beginPath(); ctx.roundRect(left, y, w, h, 18); ctx.fill(); ctx.stroke();
  ctx.fillStyle = colour; ctx.textBaseline = "middle"; ctx.textAlign = "left";
  ctx.fillText(text, left + 13, y + h / 2 + 1);
  return [left, left + w];
}

function label(text, x, y, colour, font, bg) {
  ctx.font = font; ctx.textAlign = "left"; ctx.textBaseline = "middle";
  const w = ctx.measureText(text).width;
  ctx.fillStyle = bg; ctx.beginPath(); ctx.roundRect(x - 8, y - 16, w + 16, 32, 8); ctx.fill();
  ctx.fillStyle = colour; ctx.fillText(text, x, y + 1);
}

function draw() {
  requestAnimationFrame(draw);
  sizeCanvas();
  ctx.clearRect(0, 0, cw, ch);
  const L = 78, R = 18, TOP = 54, BOT = 40, GAP = 22;
  const pw = cw - L - R, fullH = ch - TOP - BOT;
  const fh = Math.round(fullH * 0.76), sh = fullH - fh - GAP;
  const fy0 = TOP, fy1 = TOP + fh, sy0 = fy1 + GAP, sy1 = sy0 + sh;
  const now = lastT == null ? null : Math.min(performance.now() - offset, lastT + 600);
  const right = now == null ? 0 : now - 250, left = right - windowMs;
  const X = t => L + (t - left) / windowMs * pw;
  const top = Math.max(100, Math.ceil(((ceiling || 600) * 1.1) / 100) * 100);
  const FY = v => fy1 - Math.max(0, Math.min(1, v / top)) * fh;
  const SY = v => sy1 - Math.max(0, Math.min(1, v / 100)) * sh;

  // grid and axes
  ctx.font = "600 20px Figtree, system-ui, sans-serif"; ctx.textBaseline = "middle"; ctx.textAlign = "right";
  const step = top > 800 ? 200 : 100;
  for (let v = 0; v <= top; v += step) {
    const y = FY(v);
    ctx.strokeStyle = v === 0 ? "#d5d9e8" : C.grid; ctx.lineWidth = v === 0 ? 2 : 1.5;
    ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
    ctx.fillStyle = C.muted; ctx.fillText(String(v), L - 14, y);
  }
  ctx.fillStyle = C.grid; ctx.fillRect(L, sy0, pw, sh);
  for (const v of [0, 50, 100]) {
    const y = SY(v);
    ctx.strokeStyle = "#dde1ee"; ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
    ctx.fillStyle = C.muted; ctx.fillText(v + "%", L - 14, y);
  }
  ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (let s = 0; s <= windowMs / 1000; s += 5) {
    const x = L + pw - s * 1000 / windowMs * pw;
    ctx.fillStyle = C.muted; ctx.fillText(s === 0 ? "now" : `${s} s ago`, Math.min(x, L + pw - 24), sy1 + 12);
    ctx.strokeStyle = C.grid; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(x, fy0); ctx.lineTo(x, fy1); ctx.stroke();
  }

  // force ceiling
  if (ceiling) {
    const y = FY(ceiling);
    ctx.save(); ctx.strokeStyle = C.red; ctx.lineWidth = 3; ctx.setLineDash([12, 9]);
    ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke(); ctx.restore();
  }
  if (now == null) {
    ctx.font = "700 30px Figtree, system-ui, sans-serif"; ctx.fillStyle = "#9aa0bb"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
    ctx.fillText("Waiting for the rig's samples", L + pw / 2, (fy0 + fy1) / 2);
    return;
  }

  ctx.save();
  ctx.beginPath(); ctx.rect(L, 0, pw, ch); ctx.clip();

  // speed sent to the rig: a step line
  if (SP.length) {
    ctx.beginPath();
    let started = false, prevY = null;
    for (let i = 0; i < SP.length; i++) {
      const t0 = Math.max(SP[i][0], left), t1 = i + 1 < SP.length ? SP[i + 1][0] : right;
      if (t1 < left || t0 > right) continue;
      const y = SY(SP[i][1]);
      if (!started) { ctx.moveTo(X(t0), y); started = true; } else { ctx.lineTo(X(t0), y); }
      ctx.lineTo(X(Math.min(t1, right)), y);
    }
    ctx.strokeStyle = C.teal; ctx.lineWidth = 3.5; ctx.lineJoin = "round"; ctx.stroke();
    ctx.lineTo(X(right), sy1); ctx.lineTo(X(Math.max(SP[0][0], left)), sy1); ctx.closePath();
    ctx.fillStyle = C.tealFill; ctx.fill();
  }

  // force: per-column envelope and mean, bucketed on fixed times so the line does not shimmer
  const cols = Math.max(1, Math.floor(pw / 2)), bms = windowMs / cols;
  const b0 = Math.floor(left / bms), nb = cols + 2;
  const mn = new Float64Array(nb).fill(Infinity), mx = new Float64Array(nb).fill(-Infinity), sm = new Float64Array(nb), ct = new Uint32Array(nb);
  let i0 = 0, lo = 0, hi = T.length;
  while (lo < hi) { const m = (lo + hi) >> 1; if (T[m] < left - bms) lo = m + 1; else hi = m; }
  i0 = lo;
  for (let i = i0; i < T.length; i++) {
    const t = T[i]; if (t > right) break;
    const b = Math.floor(t / bms) - b0; if (b < 0 || b >= nb) continue;
    const f = F[i];
    if (f < mn[b]) mn[b] = f; if (f > mx[b]) mx[b] = f; sm[b] += f; ct[b]++;
  }
  const bx = b => X((b + b0 + 0.5) * bms);
  // envelope
  ctx.fillStyle = C.accentFill;
  let run = [];
  const flush = () => {
    if (run.length > 1) {
      ctx.beginPath();
      run.forEach((b, k) => k ? ctx.lineTo(bx(b), FY(mx[b])) : ctx.moveTo(bx(b), FY(mx[b])));
      for (let k = run.length - 1; k >= 0; k--) ctx.lineTo(bx(run[k]), FY(mn[run[k]]));
      ctx.closePath(); ctx.fill();
    }
    run = [];
  };
  for (let b = 0; b < nb; b++) { if (ct[b]) run.push(b); else flush(); }
  flush();
  ctx.beginPath();
  let pen = false;
  for (let b = 0; b < nb; b++) {
    if (!ct[b]) { pen = false; continue; }
    const x = bx(b), y = FY(sm[b] / ct[b]);
    if (pen) ctx.lineTo(x, y); else { ctx.moveTo(x, y); pen = true; }
  }
  ctx.strokeStyle = C.accent; ctx.lineWidth = 4; ctx.lineJoin = "round"; ctx.lineCap = "round"; ctx.stroke();
  ctx.restore();

  // labels on boxes, drawn over the traces and mark lines
  if (ceiling) label(`force ceiling ${ceiling}`, L + 16, FY(ceiling) - 22, C.red, "800 22px Figtree, system-ui, sans-serif", "rgba(255,255,255,.92)");
  label("speed the guard sent to the rig", L + 16, sy0 + 22, C.teal, "700 20px Figtree, system-ui, sans-serif", "rgba(238,240,246,.92)");

  // marks: run starts, contact, stops
  const shown = marks.filter(m => m.t >= left && m.t <= right).sort((a, b) => a.t - b.t);
  const rows = [[], []];
  for (const m of shown) {
    const x = X(m.t);
    const colour = m.kind === "contact" ? C.contact : TONE[m.tone] || C.ink;
    ctx.save();
    ctx.strokeStyle = colour;
    if (m.kind === "run") { ctx.lineWidth = 2; ctx.setLineDash([3, 7]); ctx.globalAlpha = .7; }
    else if (m.kind === "contact") { ctx.lineWidth = 3; ctx.setLineDash([10, 8]); }
    else { ctx.lineWidth = 3.5; }
    ctx.beginPath(); ctx.moveTo(x, fy0 - 4); ctx.lineTo(x, sy1); ctx.stroke();
    ctx.restore();
    if (m.kind === "contact" && m.force != null) {
      ctx.fillStyle = "#fff"; ctx.strokeStyle = C.contact; ctx.lineWidth = 4;
      ctx.beginPath(); ctx.arc(x, FY(m.force), 9, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    }
    // label: the top row, or the second if it would overlap
    ctx.font = "700 22px Figtree, system-ui, sans-serif";
    const w = ctx.measureText(m.label).width + 26;
    const alignRight = x + w > L + pw;
    const a0 = alignRight ? x - w : x, a1 = alignRight ? x : x + w;
    let row = rows[0].some(([p, q]) => a0 < q + 10 && a1 > p - 10) ? 1 : 0;
    const y = row === 0 ? 6 : fy0 + 10;
    rows[row].push(pill(x, y, m.label, m.kind === "run" ? "#9aa0bb" : colour, alignRight ? "right" : "left"));
  }
  if (!rigLive) {
    const text = rigSince ? `No samples from the rig since ${fmtTime(rigSince)}` : "No samples from the rig";
    ctx.font = "800 30px Figtree, system-ui, sans-serif";
    const w = ctx.measureText(text).width + 56, x = L + pw / 2 - w / 2, y = (fy0 + fy1) / 2 - 34;
    ctx.fillStyle = "rgba(255,255,255,.94)"; ctx.strokeStyle = "#e0b26b"; ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.roundRect(x, y, w, 68, 18); ctx.fill(); ctx.stroke();
    ctx.fillStyle = "#b45309"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
    ctx.fillText(text, L + pw / 2, y + 35);
  }
}

function connect() {
  const es = new EventSource("/stream");
  es.onmessage = e => apply(JSON.parse(e.data));
  es.onerror = () => { $("rigChip").className = "chip bad"; $("rigText").textContent = "view stopped"; };
}
connect();
requestAnimationFrame(draw);
</script>
</body>
</html>
"""


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", nargs="?", help="the bridge's log file (default: the newest runs/*bridge*.log, "
                                          "and a newer one when the bridge starts a new log)")
    p.add_argument("--port", type=int, default=8765, help="the page's port (default 8765)")
    p.add_argument("--bind", default="127.0.0.1", help="the page's address (default 127.0.0.1, this Mac only)")
    p.add_argument("--seconds", type=float, default=20.0, help="seconds of force shown (default 20)")
    p.add_argument("--guard-every", type=float, default=0.25,
                   help="seconds between guardctl status readings on the guest (default 0.25, at least 0.1)")
    p.add_argument("--target-dir", default=os.environ.get("QNX_TARGET_DIR", DEFAULT_TARGET),
                   help="the QNX target folder holding ssh.sh (default as scripts/qnx-deploy.sh: $QNX_TARGET_DIR "
                        "or ~/qnxprojects/targets/puncture-qemu-aarch64le)")
    p.add_argument("--guard-cmd", help="for testing: a local command whose output stands in for the guest's "
                                       "loop (each status followed by a line '@@')")
    p.add_argument("--no-guard", action="store_true", help="the rig side only: no ssh session")
    p.add_argument("--contact-counts", type=float, default=40.0,
                   help="where the contact mark goes: counts over the resting load (the guard's -d; default 40)")
    p.add_argument("--contact-smooth", type=int, default=8,
                   help="...averaged over this many samples (the guard's -n; default 8)")
    p.add_argument("--open", action="store_true", help="open the page in the browser")
    a = p.parse_args()

    auto = a.log is None
    path = newest_bridge_log() if auto else os.path.abspath(a.log)
    if not auto and not os.path.exists(path):
        p.error(f"no such log: {a.log}")
    every = max(0.1, a.guard_every)

    view = View(a.seconds, a.contact_counts, a.contact_smooth, guard_on=not a.no_guard)
    stop = threading.Event()
    follower = LogFollower(view, path, auto, stop)
    follower.start()
    session = None
    if not a.no_guard:
        if a.guard_cmd:
            cmd = shlex.split(a.guard_cmd)
        else:
            ssh = os.path.join(a.target_dir, "ssh.sh")
            if not os.path.exists(ssh):
                p.error(f"no ssh.sh in the target folder {a.target_dir} (give --target-dir, or --no-guard)")
            cmd = [ssh, guest_loop_command(every)]
        session = GuardSession(view, cmd, stop)
        session.start()

    httpd = ThreadingHTTPServer((a.bind, a.port), make_handler(view, stop, a))
    httpd.daemon_threads = True
    url = f"http://127.0.0.1:{a.port}/" if a.bind in ("127.0.0.1", "0.0.0.0") else f"http://{a.bind}:{a.port}/"
    print(f"live view: {url}", flush=True)
    shown = (os.path.relpath(path, ROOT) if path and path.startswith(ROOT + os.sep) else
             os.path.basename(path) if path else "waiting for a bridge log in runs/")
    print(f"rig side: {shown}"
          f"{' (and newer bridge logs)' if auto else ''}", flush=True)
    print("guard side: " + ("off" if a.no_guard else "a test command" if a.guard_cmd
                            else f"guardctl status every {every:g} s over one ssh session"), flush=True)
    print("Ctrl-C to stop. The view only reads.", flush=True)

    def shut(*_):
        stop.set()
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, shut)
    signal.signal(signal.SIGTERM, shut)
    if a.open:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever(poll_interval=0.2)
    finally:
        stop.set()
        if session:
            session.end()
        httpd.server_close()
        print("live view stopped", flush=True)


if __name__ == "__main__":
    main()
