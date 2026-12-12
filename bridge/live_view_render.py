#!/usr/bin/env python3
"""The live view, rendered as video from recorded logs: one MP4 per run, to sit beside the
phone footage of the rig. It only reads.

    python3 bridge/live_view_render.py LOG --guest DIR --list
    python3 bridge/live_view_render.py LOG --guest DIR --at 20:28:45 --out "01 rig wide, screen.mp4" \\
        [--sync-json "01 rig wide, sync.json" --phone "01 rig wide, phone.mov" --phone-match rig_resume=0.0 ...]

LOG is the bridge's log (bridge/bridge.py --log). DIR holds what was copied, read-only, from the
QNX guest (scripts/qnx-deploy.sh run "cat ..."):

  guard.log    /data/puncture/log/guard.log: every run armed, contact, STOP with its reason and
               depth, HOLD, HOME, and each start of the guard (its clock starts at 0 each time)
  planner.log  /data/puncture/log/planner.log (optional): the AI's speed in free air
  slm.txt      SLM's lines from the system log (optional): slog2info | grep 'slm\\.' ; who died,
               by which signal, and when SLM started the new process
  trace/       /data/puncture/trace/run-NNNN.csv (optional): the guard's own record of each run,
               one row per force sample: depth past contact, state, speed, the AI's proposal

The page is live_view.py's own page, fed by live_view.py's own View, on a virtual clock: each
frame is drawn at an exact time and captured by headless Chrome, then ffmpeg makes the MP4
(1920x1080, 30 fps by default). Nothing runs in real time, so the video is smooth and exact.

Where each thing on screen comes from:
  force, speed sent, rig state, halts, home   the bridge's log, as the live view reads it
  guard state, run, stop reason, depth at     the guard's log; each guard start is placed on the
  the stop, target, force ceiling             bridge's clock by matching its ARM, STOP and HOME
                                              events to the RESUME, STOP and HOME lines QNX sent
  depth past contact during a run             the guard's trace (its own number, per sample), or,
                                              without one, the speeds QNX sent times how long each
                                              lasted, from contact, at the guard's top speed, as
                                              the guard works it out; checked against the guard
                                              log's figure at the stop
  AI proposed                                 the trace; outside a run and before contact the
                                              planner asks its free-air speed (planner.c), read
                                              from planner.log; after contact with no trace, the
                                              last value known is held
  guard offline, killed, restarted            SLM's lines, placed on the Mac's clock by matching
                                              each guard start in SLM to the same start in the log

The bridge log's times are milliseconds since the bridge started; the Mac's clock time of that
start is the log's modification time less its last line's time (--log-start to set it).

Needs Google Chrome (or Chromium) and ffmpeg. Standard library only. Never opens a serial port,
never talks to QNX, never sends anything to the rig or the guard.
Demonstration model, not for clinical use.
"""

import argparse
import base64
import bisect
import collections
import csv
import datetime
import glob
import hashlib
import json
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import live_view as lv  # noqa: E402  (the page and the View, used as they are)
from fake_rig import checked  # noqa: E402

PRE_ROLL_MS = 25000      # log fed before the first frame, so the chart has its 20 s of history
CONTEXT_MS = 150000      # log read either side of the window, to place the guard's events
MATCH_MS = 60.0          # a guard event and a bridge line within this are the same moment
RESTART_NOTE_MS = 8000   # how long the footer and chips say a process was restarted


# ---------- the virtual clock ----------

class Clock:
    """Stands in for the time module inside live_view: the View reads time.time() only."""

    def __init__(self):
        self.now = 0.0

    def time(self):
        return self.now

    def monotonic(self):
        return self.now


CLOCK = Clock()
lv.time = CLOCK


# ---------- the bridge's log ----------

def last_line_ms(path):
    with open(path, "rb") as f:
        f.seek(0, os.SEEK_END)
        size = f.tell()
        f.seek(max(0, size - 65536))
        tail = f.read().decode("utf-8", "replace").splitlines()
    for line in reversed(tail):
        try:
            return float(line.split(" ", 1)[0])
        except ValueError:
            continue
    raise SystemExit(f"no timed line at the end of {path}")


def log_start_wall(path, given):
    """The Mac's clock time (epoch seconds) at the bridge log's time 0."""
    if given:
        return datetime.datetime.fromisoformat(given).timestamp()
    return os.stat(path).st_mtime - last_line_ms(path) / 1000.0


def offset_of_ms(f, size, target_ms):
    """Byte offset of a line at or a little before target_ms (the log's times rise; two threads
    write it, so neighbouring lines can be out of order by a millisecond or two)."""
    lo, hi = 0, size
    while hi - lo > 4096:
        mid = (lo + hi) // 2
        f.seek(mid)
        f.readline()
        t = None
        for _ in range(4):
            line = f.readline()
            if not line:
                break
            try:
                t = float(line.split(b" ", 1)[0])
                break
            except ValueError:
                continue
        if t is None or t >= target_ms:
            hi = mid
        else:
            lo = mid
    return lo


def read_log(path, t0, t1):
    """Every line of the bridge's log from t0 to t1 (ms), as text, oldest first."""
    out = []
    with open(path, "rb") as f:
        size = os.fstat(f.fileno()).st_size
        f.seek(offset_of_ms(f, size, t0 - 2000.0))
        if f.tell():
            f.readline()
        for raw in f:
            try:
                t = float(raw.split(b" ", 1)[0])
            except ValueError:
                continue
            if t < t0:
                continue
            if t > t1 + 2000.0:
                break
            if t <= t1:
                out.append(raw.decode("utf-8", "replace").rstrip("\r\n"))
    return out


class Bridge:
    """The bridge log's lines in a stretch of time, in the forms the renderer needs."""

    def __init__(self, lines):
        self.lines = lines
        self.items = []             # (t, kind, data) as live_view.parse_log_line gives them
        self.cmds = []              # (t, cmd, arg): every valid line QNX sent the rig
        self.comments = []          # (t, text) from the rig
        self.samples = []           # (t, rig_ms, force, state)
        self.by_rig_ms = {}
        for line in lines:
            p = lv.parse_log_line(line)
            if p:
                self.items.append(p)
                t, kind, data = p
                if kind == "F":
                    self.samples.append((t, data[1], data[2], data[4]))
                    self.by_rig_ms[data[1]] = t
                elif kind == "N":
                    self.cmds.append((t, data[1], data[2]))
                elif kind == "#":
                    self.comments.append((t, data))
        self.sample_t = [s[0] for s in self.samples]
        # the speed QNX sent, as steps: (t, speed); STOP and HOME send 0
        self.speed_steps = []
        last = None
        for t, cmd, arg in self.cmds:
            v = arg if cmd == "SPEED" else 0 if cmd in ("STOP", "HOME") else last
            if v is not None and v != last:
                self.speed_steps.append((t, v))
                last = v
        self.speed_t = [s[0] for s in self.speed_steps]

    def speed_at(self, t):
        i = bisect.bisect_right(self.speed_t, t) - 1
        return self.speed_steps[i][1] if i >= 0 else 0

    def travel_mm(self, t0, t1, top_mm_s):
        """Travel from t0 to t1 at the speeds QNX sent (the guard's own sum: speed x time)."""
        if t1 <= t0:
            return 0.0
        total = 0.0
        i = max(0, bisect.bisect_right(self.speed_t, t0) - 1)
        while i < len(self.speed_steps):
            a = max(t0, self.speed_steps[i][0])
            b = min(t1, self.speed_steps[i + 1][0] if i + 1 < len(self.speed_steps) else t1)
            if a >= t1:
                break
            if b > a and self.speed_steps[i][0] <= t1:
                total += self.speed_steps[i][1] / 100.0 * top_mm_s * (b - a) / 1000.0
            i += 1
        return total

    def force_at(self, t, n=8):
        """The newest sample at t, and the mean of the newest n (the guard's smoothing)."""
        i = bisect.bisect_right(self.sample_t, t)
        if i == 0:
            return None, None
        window = [s[2] for s in self.samples[max(0, i - n):i]]
        return self.samples[i - 1][2], sum(window) / len(window)

    def anchors(self):
        """Moments the guard also logs: RESUME (ARM, or a RESUME sent again), the first STOP after
        a SPEED (the guard's STOP), and HOME."""
        out = {"resume": [], "stop": [], "home": []}
        moving = False
        for t, cmd, _arg in self.cmds:
            if cmd == "RESUME":
                out["resume"].append(t)
            elif cmd == "HOME":
                out["home"].append(t)
            elif cmd == "STOP" and moving:
                out["stop"].append(t)
            if cmd in ("SPEED", "STOP", "HOME", "RESUME"):
                moving = cmd == "SPEED"
        return out


# ---------- the guard's log ----------

ARMED_RE = re.compile(r"^run (\d+) armed: resting load (-?[\d.]+)(?:; target ([\d.]+) mm past contact, ceiling (\d+))?")
RULES_RE = re.compile(r"target ([\d.]+) mm past contact; ceiling (\d+)")
HOLD_RE = re.compile(r"^HOLD: (.+?) \[")
DEPTH_RE = re.compile(r"(-?[\d.]+) mm past contact")
EVENT_RE = re.compile(r"^guard: \[\s*([\d.]+) ms\] (.*)$")

# the guard's words for why it stopped (guard.c, stop_run) -> guardctl's names (guardctl.c, stop_name)
STOP_NAMES = [("target depth reached", "target depth reached"), ("no skin within reach", "no skin within reach"),
              ("signal lost after contact", "signal lost after contact"), ("force ceiling", "force ceiling"),
              ("obstruction", "obstruction"), ("the rig halted the needle", "rig halted it"),
              ("the rig did not start", "rig halted it"), ("the guard was paused", "guard paused"),
              ("run too long", "run too long"), ("the layer gave", "the layer gave"), ("the skin gave", "the layer gave"),
              ("operator", "operator")]
# the guard's hold words (guard.c, hold_text) -> bits (puncture_guard.h)
HOLD_BITS = [("stale", 0x01), ("force link", 0x02), ("planner", 0x04), ("below the resting", 0x08),
             ("needle link", 0x10)]


def stop_name(reason):
    low = reason.lower()
    for words, name in STOP_NAMES:
        if low.startswith(words) or words in low:
            return name
    return reason


def split_stop(text):
    """'STOP (reason); tail' -> (reason, tail). The reason can hold brackets of its own."""
    body = text[len("STOP ("):]
    i = body.rfind("); ")
    if i >= 0:
        return body[:i], body[i + 3:]
    return body.rstrip(")"), ""


class Instance:
    """One run of the guard program, from its start: its events in its own milliseconds."""

    def __init__(self, index):
        self.index = index
        self.events = []        # (ms, text)
        self.offset = None      # bridge ms = guard ms + offset
        self.matches = 0
        self.timeline = []      # (bridge t, snapshot dict), built once the offset is known

    def anchors(self):
        out = []
        for ms, text in self.events:
            if ARMED_RE.match(text) or text.startswith("the rig is still latched: RESUME sent again"):
                out.append(("resume", ms))
            elif text.startswith("STOP ("):
                out.append(("stop", ms))
            elif text.startswith("HOME: the needle rises") or text.startswith("HOME: needle raised") or \
                    text.startswith("HOME written again"):
                out.append(("home", ms))
        return out

    def place(self, bridge_anchors, span):
        """Find this guard's offset to the bridge's clock. Only one guard writes to /dev/needle at a
        time, so at the right offset the match goes both ways: every ARM, STOP and HOME it logged
        inside the stretch of log read lines up with a RESUME, STOP or HOME line QNX sent, and every
        such line while this guard was running lines up with one of its events. At least two must."""
        mine = self.anchors()
        if not mine:
            return
        c0, c1 = span
        first, last = self.events[0][0], self.events[-1][0]
        best = None
        tried = set()
        for kind, ms in mine:
            for t in bridge_anchors[kind]:
                off = round(t - ms, 1)
                if off in tried or last + off < c0 or first + off > c1:
                    continue
                tried.add(off)
                pairs, used, miss = [], set(), 0
                for k2, ms2 in mine:
                    x = ms2 + off
                    if x < c0 or x > c1:
                        continue
                    ts = bridge_anchors[k2]
                    j = bisect.bisect_left(ts, x - MATCH_MS)
                    if j < len(ts) and abs(ts[j] - x) <= MATCH_MS:
                        pairs.append(ts[j] - ms2)
                        used.add((k2, j))
                    else:
                        miss += 1
                a, z = max(c0, first + off), min(c1, last + off + MATCH_MS)
                spare = sum(1 for k2, ts in bridge_anchors.items() for j, x in enumerate(ts)
                            if a <= x <= z and (k2, j) not in used)
                if len(pairs) < 2 or miss > 1 or spare > 1:
                    continue
                score = (len(pairs) - miss - spare, len(pairs), -sum(abs(p - off) for p in pairs))
                if best is None or score > best[0]:
                    best = (score, pairs)
        if best:
            pairs = sorted(best[1])
            self.offset = pairs[len(pairs) // 2]
            self.matches = len(pairs)

    def build(self, defaults):
        """Snapshots of what guardctl status would say, at each event, on the bridge's clock."""
        s = dict(state="IDLE", hold=0, run=0, resting=0.0, target=defaults["target"], ceiling=defaults["ceiling"],
                 contact=0, contact_t=None, last_stop="none", depth=0.0, armed_t=None, stop_t=None)
        self.timeline = [(self.offset, dict(s))]
        for ms, text in self.events:
            t = ms + self.offset
            m = RULES_RE.search(text)
            if m and text.startswith("stop rules"):
                s["target"], s["ceiling"] = float(m.group(1)), int(m.group(2))
            m = ARMED_RE.match(text)
            if m:
                s.update(state="ADVANCE", hold=0, run=int(m.group(1)), resting=float(m.group(2)), contact=0,
                         contact_t=None, depth=0.0, armed_t=t, stop_t=None, last_stop=s["last_stop"])
                if m.group(3):
                    s["target"], s["ceiling"] = float(m.group(3)), int(m.group(4))
            elif text.startswith("contact:"):
                s.update(contact=1, contact_t=t)
            elif text.startswith("HOLD:"):
                m = HOLD_RE.match(text)
                words = (m.group(1) if m else text).lower()
                s.update(state="HOLD", hold=sum(b for w, b in HOLD_BITS if w in words) or 0x01)
            elif text.startswith("fault cleared"):
                s.update(state="ADVANCE", hold=0)
            elif text.startswith("STOP ("):
                reason, tail = split_stop(text)
                m = DEPTH_RE.search(tail)
                s.update(state="STOPPED", hold=0, last_stop=stop_name(reason), stop_t=t,
                         depth=float(m.group(1)) if m and "before contact" not in tail else 0.0,
                         stop_text=reason)
            elif text.startswith("HOME: the needle rises") or text.startswith("HOME: needle raised"):
                s.update(state="IDLE", hold=0)
            else:
                continue
            self.timeline.append((t, dict(s)))
        self.times = [x[0] for x in self.timeline]

    def at(self, t):
        i = bisect.bisect_right(self.times, t) - 1
        return self.timeline[max(0, i)][1]


def read_guard_log(path):
    instances, cur, last_ms = [], None, None
    with open(path, errors="replace") as f:
        for line in f:
            m = EVENT_RE.match(line.rstrip("\n"))
            if not m:
                continue
            ms, text = float(m.group(1)), m.group(2)
            if cur is None or text.startswith("started at force sample") or (last_ms is not None and ms < last_ms - 1000):
                cur = Instance(len(instances))
                instances.append(cur)
            cur.events.append((ms, text))
            last_ms = ms
    return instances


# ---------- SLM's lines ----------

SLM_RE = re.compile(r"^(\w{3}) +(\d+) (\d\d):(\d\d):(\d\d(?:\.\d+)?)\s+slm\.\S+\s+\S+\s+\S+\s+slm: (.*)$")
MONTHS = {m: i + 1 for i, m in enumerate("Jan Feb Mar Apr May Jun Jul Aug Sep Oct Nov Dec".split())}


def read_slm(path, year, tz):
    """SLM's process events: (guest epoch s, component, what, pid, signal)."""
    out = []
    with open(path, errors="replace") as f:
        for line in f:
            m = SLM_RE.match(line.rstrip("\n"))
            if not m:
                continue
            mon, day, hh, mm, ss, msg = m.groups()
            wall = datetime.datetime(year, MONTHS[mon], int(day), int(hh), int(mm), tzinfo=tz).timestamp() + float(ss)
            c = re.match(r"^Component '([\w-]+)'", msg)
            if not c:
                continue
            comp = c.group(1)
            if "Spawned process with pid" in msg:
                out.append((wall, comp, "spawned", int(msg.rsplit(" ", 1)[1]), None))
            elif "terminated by uncaught signal" in msg:
                out.append((wall, comp, "signal", int(re.search(r"pid (\d+)", msg).group(1)),
                            int(msg.rsplit(" ", 1)[1])))
            elif "terminated by SLM" in msg:
                out.append((wall, comp, "stopped", int(re.search(r"pid (\d+)", msg).group(1)), None))
            elif re.search(r"\(pid \d+\) died", msg):
                out.append((wall, comp, "died", int(re.search(r"pid (\d+)", msg).group(1)), None))
            elif "waitfor path" in msg and msg.endswith("done"):
                out.append((wall, comp, "ready", None, None))
    return out


# ---------- the guard's traces ----------

def read_trace(path):
    with open(path) as f:
        head = f.readline()
        rows = list(csv.DictReader(f))
    m = re.search(r"run (\d+), resting load ([\d.]+), top speed ([\d.]+) mm/s", head)
    return {"run": int(m.group(1)) if m else None, "top": float(m.group(3)) if m else None,
            "rows": [{k: float(v) for k, v in r.items()} for r in rows if r.get("rig_ms")], "path": path}


# ---------- what the guard would have said ----------

class GuardModel:
    """guardctl status at any moment, rebuilt from the guard's log, the bridge's lines, the trace
    and SLM's lines."""

    def __init__(self, bridge, instances, args, log_wall0, slm, traces, free_air):
        self.b, self.args, self.log_wall0, self.free_air = bridge, args, log_wall0, free_air
        self.notes = []
        self.last_proposal = free_air
        anchors = bridge.anchors()
        span = (bridge.items[0][0], bridge.items[-1][0]) if bridge.items else (0.0, 0.0)
        defaults = {"target": 5.0, "ceiling": 600}
        for inst in instances:
            inst.place(anchors, span)
        # The guard's log is in time order and one guard runs at a time: keep the best-matched
        # placements first, then only those that fit before or after them in the log's order.
        kept = []
        for inst in sorted((i for i in instances if i.offset is not None), key=lambda i: (-i.matches, -i.index)):
            a, z = inst.events[0][0] + inst.offset, inst.events[-1][0] + inst.offset
            ok = True
            for k in kept:
                ka, kz = k.events[0][0] + k.offset, k.events[-1][0] + k.offset
                if (inst.index < k.index and z > ka + MATCH_MS) or (inst.index > k.index and a < kz - MATCH_MS):
                    ok = False
                    break
            if ok:
                kept.append(inst)
            else:
                inst.offset = None
        self.instances = sorted(kept, key=lambda i: i.offset)
        for inst in self.instances:
            for _ms, text in inst.events:
                m = RULES_RE.search(text)
                if m:
                    defaults = {"target": float(m.group(1)), "ceiling": int(m.group(2))}
                    break
            inst.build(defaults)
        self.starts = [i.offset for i in self.instances]
        self.top = args.top_mm_s
        # SLM: guest clock -> bridge ms, by matching guard starts
        self.slm_events = []
        self.offline = []           # (from t, to t)
        self.guest_offset = None
        if slm:
            spawns = [e for e in slm if e[1] == "puncture-guard" and e[2] == "spawned"]
            diffs = []
            for inst in self.instances:
                mac_start = log_wall0 + inst.offset / 1000.0
                near = min(spawns, key=lambda e: abs(e[0] - mac_start), default=None)
                if near and abs(near[0] - mac_start) < 5.0:
                    diffs.append(mac_start - near[0])
            if diffs:
                diffs.sort()
                self.guest_offset = diffs[len(diffs) // 2]
                self.notes.append(f"SLM's clock: the guest's clock is {self.guest_offset:+.3f} s from the Mac's "
                                  f"({len(diffs)} guard start(s) matched)")
            else:
                self.notes.append("SLM's lines not used: no guard start in them matches one in the guard's log")
            if self.guest_offset is not None:
                for wall, comp, what, pid, sig in slm:
                    t = (wall + self.guest_offset - log_wall0) * 1000.0
                    self.slm_events.append((t, comp, what, pid, sig))
                self._offline_windows()
        # traces: kept only when they belong to a run in this stretch (a restarted guard counts
        # its runs from 1 again and overwrites run-0001.csv and on)
        self.traces = {}
        for inst in self.instances:
            for t, snap in inst.timeline:
                if snap["armed_t"] == t and span[0] <= t <= span[1] and snap["run"] in traces:
                    tr = traces[snap["run"]]
                    first = tr["rows"][0] if tr["rows"] else None
                    bt = self.b.by_rig_ms.get(int(first["rig_ms"])) if first else None
                    if bt is not None and abs(bt - t) < 200.0:
                        self._use_trace(inst.index, snap["run"], tr)
                    else:
                        self.notes.append(f"{os.path.basename(tr['path'])} is from another run with the same number; "
                                          f"not used for guard run {snap['run']} at {self.fmt(t)}")

    def fmt(self, t):
        return datetime.datetime.fromtimestamp(self.log_wall0 + t / 1000.0).strftime("%H:%M:%S.%f")[:-3]

    def _use_trace(self, index, run, tr):
        rows = []
        for r in tr["rows"]:
            bt = self.b.by_rig_ms.get(int(r["rig_ms"]))
            if bt is not None:
                rows.append((bt, r))
        rows.sort(key=lambda x: x[0])
        if tr["top"]:
            self.top = tr["top"]
        peak, peaks = 0.0, []
        for _t, r in rows:
            peak = max(peak, r["smoothed"])
            peaks.append(peak)
        self.traces[(index, run)] = {"t": [x[0] for x in rows], "rows": [x[1] for x in rows], "peak": peaks,
                                     "name": os.path.basename(tr["path"])}
        self.notes.append(f"{os.path.basename(tr['path'])}: the guard's own record of run {run}, "
                          f"{len(rows)} of {len(tr['rows'])} rows found in the bridge's log")

    def _offline_windows(self):
        """From a guard's death to its successor's channel being up, as SLM saw it."""
        ev = [e for e in self.slm_events if e[1] == "puncture-guard"]
        for i, (t, _c, what, pid, _s) in enumerate(ev):
            if what != "died":
                continue
            up = next((e[0] for e in ev[i + 1:] if e[2] == "ready"), None)
            if up is not None and up - t < 60000:
                self.offline.append((t, up))

    def poll_times(self):
        """Every moment the guard's state changed, on the bridge's clock."""
        out = [t for inst in self.instances for t, _s in inst.timeline]
        out += [x for w in self.offline for x in w]
        return sorted(out)

    def instance_at(self, t):
        i = bisect.bisect_right(self.starts, t) - 1
        return self.instances[i] if i >= 0 else None

    def trace_row(self, inst, run, t):
        """The guard's trace row in force at t, with the run's peak so far, or None."""
        tr = self.traces.get((inst.index, run))
        if not tr:
            return None
        i = bisect.bisect_right(tr["t"], t) - 1
        if i < 0 or t > tr["t"][-1] + 50.0:
            return None
        return dict(tr["rows"][i], peak=tr["peak"][i])

    def depth_during(self, inst, snap, t):
        row = self.trace_row(inst, snap["run"], t)
        if row is not None:
            return row["press_um"] / 1000.0, "trace"
        return self.b.travel_mm(snap["contact_t"], t, self.top), "speeds"

    def status(self, t):
        for a, z in self.offline:
            if a <= t < z:
                return {"error": "the guard is not running"}
        inst = self.instance_at(t)
        if inst is None:
            return {"error": "the guard is not running"}
        s = inst.at(t)
        running = s["state"] in ("ADVANCE", "HOLD")
        force, smoothed = self.b.force_at(t)
        row = self.trace_row(inst, s["run"], t) if s["run"] else None
        depth = s["depth"]
        if running and s["contact"]:
            depth = self.depth_during(inst, s, t)[0]
        elif running:
            depth = 0.0
        if row is not None:
            proposed = int(row["proposal"])
        elif running and s["contact"]:
            proposed = self.last_proposal   # not logged: the last proposal known
        else:
            proposed = self.free_air        # the planner asks its free-air speed until contact (planner.c)
        self.last_proposal = proposed
        return {"state": s["state"], "hold": s["hold"], "run": s["run"],
                "speed": self.b.speed_at(t) if running else 0, "proposed": proposed,
                "force": force if force is not None else 0, "smoothed": smoothed or 0.0,
                "resting": s["resting"], "peak": row["peak"] if row is not None else 0.0,
                "contact": s["contact"], "depth": depth, "target": s["target"],
                "slope": row["slope"] if row is not None else 0.0, "ceiling": s["ceiling"],
                "last_stop": s["last_stop"]}


# ---------- the run to render ----------

def find_run(bridge, near):
    """The RESUME that starts the run nearest `near` (bridge ms), the rig's halt after it, and
    the rig's "needle raised" after that."""
    resumes = [t for t, c, _a in bridge.cmds if c == "RESUME"]
    if not resumes:
        raise SystemExit("no RESUME near that time in the bridge's log")
    r = min(resumes, key=lambda t: abs(t - near))
    i = resumes.index(r)
    while i > 0 and r - resumes[i - 1] < 1500.0:   # the guard sends RESUME again if the first was lost
        i -= 1
        r = resumes[i]
    nxt = next((t for t in resumes if t > r + 1500.0), None)
    out = {"resume_qnx": r}
    for t, text in bridge.comments:
        if t < r or (nxt and t >= nxt):
            continue
        c = lv.parse_comment(text)
        if c is None:
            continue
        if c["kind"] == "resume" and "rig_resume" not in out:
            out["rig_resume"] = t
        elif c["kind"] == "halt" and "rig_halt" not in out:
            out["rig_halt"], out["halt_text"], out["halt_mm"] = t, c["why"], c["mm"]
        elif c["kind"] == "rising" and "rig_halt" in out and "home_rising" not in out:
            out["home_rising"] = t
        elif c["kind"] == "raised" and "home_rising" in out and "home_raised" not in out:
            out["home_raised"] = t
    moving = False
    for t, c, _a in bridge.cmds:   # the first STOP QNX sent while the needle was moving
        if t <= r:
            continue
        if c == "STOP" and moving:
            out["stop_qnx"] = t
            break
        moving = c == "SPEED"
    return out


# ---------- headless Chrome, over the DevTools protocol ----------

class WebSocket:
    """Just enough of RFC 6455 for the DevTools protocol: text frames, client side."""

    def __init__(self, url):
        m = re.match(r"ws://([^/:]+):(\d+)(/.*)", url)
        host, port, path = m.group(1), int(m.group(2)), m.group(3)
        self.sock = socket.create_connection((host, port), timeout=120)
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\n"
                           f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        head = b""
        while b"\r\n\r\n" not in head:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("DevTools closed the connection")
            head += chunk
        head, self.buf = head.split(b"\r\n\r\n", 1)
        if b" 101 " not in head.split(b"\r\n", 1)[0]:
            raise ConnectionError(head.decode(errors="replace"))
        accept = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest())
        if accept not in head:
            raise ConnectionError("bad WebSocket handshake")

    def _read(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(max(65536, n - len(self.buf)))
            if not chunk:
                raise ConnectionError("DevTools closed the connection")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def send(self, text):
        data = text.encode()
        head = bytearray([0x81])
        n = len(data)
        if n < 126:
            head.append(0x80 | n)
        elif n < 65536:
            head += bytes([0x80 | 126]) + struct.pack(">H", n)
        else:
            head += bytes([0x80 | 127]) + struct.pack(">Q", n)
        mask = os.urandom(4)
        head += mask
        body = bytes(b ^ mask[i & 3] for i, b in enumerate(data)) if n < 4096 else _mask(data, mask)
        self.sock.sendall(bytes(head) + body)

    def recv(self):
        parts = []
        while True:
            b0, b1 = self._read(2)
            n = b1 & 0x7F
            if n == 126:
                n = struct.unpack(">H", self._read(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", self._read(8))[0]
            if b1 & 0x80:
                mask = self._read(4)
                payload = _mask(self._read(n), mask)
            else:
                payload = self._read(n)
            op = b0 & 0x0F
            if op == 0x8:
                raise ConnectionError("DevTools closed the connection")
            if op == 0x9:   # ping
                continue
            if op in (0x1, 0x2, 0x0):
                parts.append(payload)
                if b0 & 0x80:
                    return b"".join(parts).decode()


def _mask(data, mask):
    n = len(data)
    whole = (mask * (n // 4 + 1))[:n]
    return (int.from_bytes(data, "big") ^ int.from_bytes(whole, "big")).to_bytes(n, "big")


class Chrome:
    def __init__(self, path):
        self.profile = tempfile.mkdtemp(prefix="puncture-render-")
        self.proc = subprocess.Popen(
            [path, "--headless=new", "--remote-debugging-port=0", f"--user-data-dir={self.profile}",
             "--no-first-run", "--no-default-browser-check", "--hide-scrollbars", "--mute-audio",
             "--force-device-scale-factor=1", "--window-size=1920,1080", "--disable-extensions",
             "--disable-background-timer-throttling", "--disable-renderer-backgrounding",
             "--disable-backgrounding-occluded-windows", "about:blank"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        port_file = os.path.join(self.profile, "DevToolsActivePort")
        for _ in range(200):
            if os.path.exists(port_file) and open(port_file).read().strip():
                break
            time.sleep(0.05)
        port = int(open(port_file).read().split()[0])
        page = None
        for _ in range(100):
            targets = json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/json/list"))
            page = next((x for x in targets if x.get("type") == "page"), None)
            if page:
                break
            time.sleep(0.05)
        self.ws = WebSocket(page["webSocketDebuggerUrl"])
        self.next_id = 0
        self.events = collections.deque()

    def call(self, method, **params):
        self.next_id += 1
        my = self.next_id
        self.ws.send(json.dumps({"id": my, "method": method, "params": params}))
        while True:
            msg = json.loads(self.ws.recv())
            if msg.get("id") == my:
                if "error" in msg:
                    raise RuntimeError(f"{method}: {msg['error']}")
                return msg.get("result", {})
            self.events.append(msg)

    def wait_event(self, name, timeout=30.0):
        end = time.time() + timeout
        while time.time() < end:
            while self.events:
                if self.events.popleft().get("method") == name:
                    return
            msg = json.loads(self.ws.recv())
            if msg.get("method") == name:
                return
        raise TimeoutError(name)

    def evaluate(self, expr):
        r = self.call("Runtime.evaluate", expression=expr, awaitPromise=True, returnByValue=True)
        if "exceptionDetails" in r:
            raise RuntimeError(json.dumps(r["exceptionDetails"])[:2000])
        return r.get("result", {}).get("value")

    def close(self):
        try:
            self.call("Browser.close")
        except Exception:
            pass
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        shutil.rmtree(self.profile, ignore_errors=True)


def find_chrome(given):
    for p in [given, os.environ.get("CHROME"), "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
              "/Applications/Chromium.app/Contents/MacOS/Chromium", shutil.which("google-chrome"),
              shutil.which("chromium"), shutil.which("chromium-browser")]:
        if p and os.path.exists(p):
            return p
    raise SystemExit("no Chrome found: give --chrome")


# ---------- the page, driven frame by frame ----------

# Runs before the page's own script: the page's clock becomes the virtual one, its animation
# loop and its stream are switched off, and __step draws one frame at a given time.
PRELUDE = r"""
(() => {
  let vt = 0;
  const realRAF = window.requestAnimationFrame.bind(window);
  performance.now = () => vt;
  window.requestAnimationFrame = () => 0;
  window.EventSource = function () { this.close = () => {}; };
  const TONES = { red: "#dc2626", amber: "#b45309", blue: "#2f6bea", green: "#16a34a", ink: "#151a33" };
  let defaults = null;
  function extras(x, d) {
    const spans = [...document.querySelectorAll(".drow > span:last-child")];
    if (!defaults) defaults = spans.map(s => s.textContent);
    const rows = [x.guard_row, x.planner_row];
    spans.forEach((s, i) => {
      const r = rows[i];
      const text = r ? r[0] : defaults[i], colour = r ? (TONES[r[1]] || "") : "";
      if (s.textContent !== text) s.textContent = text;
      if (s.style.color !== colour) s.style.color = colour;
      s.style.fontWeight = r ? "800" : "";
    });
    if (x.guard_chip) document.getElementById("guardText").textContent = x.guard_chip;
    if (x.reason_sub != null) document.getElementById("reasonSub").textContent = x.reason_sub;
    const g = d.guard && d.guard.status;
    if (g && g.proposed == null) {
      for (const f of document.querySelectorAll(".fact")) if (f.textContent.startsWith("AI proposed")) f.remove();
    }
  }
  window.__step = (d, t) => {
    vt = t;
    apply(d);
    extras(d.extra || {}, d);
    draw();
    for (const a of document.getAnimations()) { a.pause(); a.currentTime = t % 1000; }
    return new Promise(r => realRAF(() => realRAF(() => r(true))));
  };
})();
"""


def serve_page():
    files = {"/logo.png": os.path.join(lv.ASSETS, "puncture-logo.png"),
             "/mark.png": os.path.join(lv.ASSETS, "puncture-mark.png")}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                body, ctype = lv.PAGE.encode(), "text/html; charset=utf-8"
            elif path in files:
                body, ctype = open(files[path], "rb").read(), "image/png"
            else:
                self.send_response(404)
                self.end_headers()
                return
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd


# ---------- the render ----------

class Extras:
    """What SLM's lines add: events in the list, and for a few seconds a word in the footer, the
    guard chip and the guard card's second line. Times on the bridge's clock."""

    def __init__(self, model):
        self.events = []        # (t, text, tone)
        self.spans = []         # (from, to, key, value)
        ev = model.slm_events
        for i, (t, comp, what, pid, sig) in enumerate(ev):
            if what != "died":
                continue
            killed = next((e for e in ev[i:i + 4] if e[2] == "signal" and e[3] == pid), None)
            how = f" (signal {killed[4]})" if killed else ""
            verb = "killed" if killed and killed[4] == 9 else "stopped"
            if comp == "puncture-guard":
                up = next((e[0] for e in ev[i + 1:] if e[1] == comp and e[2] == "ready"), None)
                self.events.append((t, f"QNX guard {verb}{how}: the needle driver stopped the needle", "red"))
                if up is not None:
                    dt = (up - t) / 1000.0
                    self.events.append((up, f"SLM restarted the QNX guard in {dt:.2f} s: it starts idle", "blue"))
                    self.spans += [(t, up, "guard_row", (f"{verb}: SLM restarts it", "red")),
                                   (t, up, "reason_sub", "the needle driver stopped it when the guard died"),
                                   (up, up + RESTART_NOTE_MS, "guard_row", (f"restarted by SLM in {dt:.2f} s", "blue")),
                                   (up, up + RESTART_NOTE_MS, "guard_chip", "restarted by SLM"),
                                   (up, up + RESTART_NOTE_MS, "reason_sub", "restarted by SLM: a new guard starts idle")]
            elif comp == "puncture-planner" and killed:
                new = next((e[0] for e in ev[i + 1:] if e[1] == comp and e[2] == "spawned"), None)
                self.events.append((t, f"AI planner {verb}{how}; SLM restarts it", "amber"))
                if new is not None:
                    ms = new - t
                    self.events.append((new, f"SLM restarted the AI planner in {ms:.0f} ms", "blue"))
                    self.spans.append((t, new + RESTART_NOTE_MS, "planner_row",
                                       ("restarted by SLM", "amber")))
        self.events.sort()

    def at(self, t):
        out = {}
        for a, z, key, value in self.spans:
            if a <= t < z:
                out[key] = value
        return out


def render(a):
    log = os.path.abspath(a.log)
    wall0 = log_start_wall(log, a.log_start)
    tz = datetime.datetime.fromtimestamp(wall0).astimezone().tzinfo

    def to_ms(hms):
        day = datetime.datetime.fromtimestamp(wall0)
        hh, mm, ss = hms.split(":")
        when = day.replace(hour=int(hh), minute=int(mm), second=0, microsecond=0).timestamp() + float(ss)
        if when < wall0:
            when += 86400
        return (when - wall0) * 1000.0

    def fmt(t, ms=True):
        s = datetime.datetime.fromtimestamp(wall0 + t / 1000.0).astimezone()
        return s.isoformat(timespec="milliseconds" if ms else "seconds")

    guest = a.guest
    instances = read_guard_log(os.path.join(guest, "guard.log"))
    slm = None
    slm_path = os.path.join(guest, "slm.txt")
    if os.path.exists(slm_path):
        slm = read_slm(slm_path, datetime.datetime.fromtimestamp(wall0).year, tz)
    traces = {}
    for p in sorted(glob.glob(os.path.join(guest, "trace", "run-*.csv"))):
        tr = read_trace(p)
        if tr["run"] is not None and tr["rows"]:
            traces[tr["run"]] = tr
    free_air = 80
    planner_log = os.path.join(guest, "planner.log")
    if os.path.exists(planner_log):
        m = re.findall(r"(\d+)% in free air", open(planner_log, errors="replace").read())
        if m:
            free_air = int(m[-1])

    if a.list:
        return list_runs(log, wall0, instances, a, slm, traces, free_air, fmt)

    near = a.at_ms if a.at_ms is not None else to_ms(a.at)
    probe = Bridge(read_log(log, near - 60000, near + 120000))
    run = find_run(probe, near)
    if "home_raised" not in run:
        raise SystemExit("the rig never reported its needle raised after this run")
    t_from = run["resume_qnx"] - a.before * 1000.0
    t_to = run["home_raised"] + a.after * 1000.0
    bridge = Bridge(read_log(log, t_from - CONTEXT_MS, t_to + CONTEXT_MS))
    model = GuardModel(bridge, instances, a, wall0, slm, traces, free_air)
    extras = Extras(model) if model.slm_events else None

    # the guard's own view of this run
    inst = model.instance_at(run["resume_qnx"] + 50.0)
    info = {}
    if inst:
        s = inst.at(run["resume_qnx"] + 50.0)
        stop_snap = next((snap for t, snap in inst.timeline
                          if snap["run"] == s["run"] and snap["state"] == "STOPPED" and t >= run["resume_qnx"]
                          and t <= t_to), None)
        info = {"guard_start": inst.index + 1, "guard_run": s["run"], "armed": s["armed_t"],
                "guard_anchors": inst.matches}
        if s.get("contact_t") is None:
            later = inst.at(run.get("rig_halt", t_to))
            if later["run"] == s["run"] and later["contact_t"]:
                info["contact"] = later["contact_t"]
        if stop_snap:
            info.update(stop=stop_snap["stop_t"], result=stop_snap["last_stop"], depth=stop_snap["depth"],
                        contact=stop_snap["contact_t"] or info.get("contact"))
    print(f"run: RESUME at {fmt(run['resume_qnx'])} (bridge {run['resume_qnx']:.1f} ms), "
          f"rig halt: {run.get('halt_text', '?')} at {run.get('halt_mm', '?')} mm, needle raised at {fmt(run['home_raised'])}")
    if info.get("guard_run"):
        print(f"guard: start {info['guard_start']} in its log ({info['guard_anchors']} events matched), run {info['guard_run']}, "
              + (f"stopped: {info['result']}, {info['depth']:.2f} mm past contact" if info.get("result") else "no STOP logged"))
    for n in model.notes:
        print("note:", n)

    # depth check: the speeds QNX sent, from contact to the stop, against the guard's figure
    check = None
    if info.get("contact") and info.get("stop"):
        rebuilt = bridge.travel_mm(info["contact"], info["stop"], model.top)
        check = {"guard_log_mm": info["depth"], "from_speeds_mm": round(rebuilt, 3), "top_mm_s": model.top}
        tr = model.traces.get((inst.index, info["guard_run"])) if inst else None
        if tr:
            check["trace_mm"] = max(r["press_um"] for r in tr["rows"]) / 1000.0
        print(f"depth check: guard log {info['depth']:.2f} mm; from the speeds QNX sent {rebuilt:.3f} mm"
              + (f"; trace {check['trace_mm']:.3f} mm" if "trace_mm" in check else ""))
    elif info.get("contact"):
        upto = run.get("stop_qnx") or run.get("rig_halt")
        if upto:
            rebuilt = bridge.travel_mm(info["contact"], upto, model.top)
            check = {"guard_log_mm": None, "from_speeds_mm": round(rebuilt, 3), "top_mm_s": model.top,
                     "note": "the guard logged no STOP for this run; depth from the speeds QNX sent up to the rig's halt"}
            print(f"depth check: no STOP in the guard's log; from the speeds QNX sent up to the halt {rebuilt:.3f} mm")

    if a.dry_run:
        return 0

    # ---- frames ----
    fps = a.fps
    n_frames = int(round((t_to - t_from) / 1000.0 * fps)) + 1
    view = lv.View(a.seconds, a.contact_counts, a.contact_smooth, guard_on=True)
    view.set_log("bridge log", "following")
    items = [p for p in bridge.items if p[0] >= t_from - PRE_ROLL_MS]
    k = 0
    next_ev = 0
    ev_list = [e for e in (extras.events if extras else []) if e[0] >= t_from - PRE_ROLL_MS]

    polls = model.poll_times()
    next_poll = bisect.bisect_right(polls, t_from - PRE_ROLL_MS)

    def advance(t, poll):
        nonlocal next_poll
        if poll:
            while next_poll < len(polls) and polls[next_poll] + 0.5 <= t:
                te = polls[next_poll] + 0.5
                feed(te)
                view.guard_status(model.status(te))
                next_poll += 1
        feed(t)
        if poll:
            view.guard_status(model.status(t))

    def feed(t):
        nonlocal k, next_ev
        CLOCK.now = wall0 + t / 1000.0
        j = k
        while j < len(items) and items[j][0] <= t:
            j += 1
        if j > k:
            view.ingest(items[k:j], end_t=t, end_wall=CLOCK.now)
            k = j
        while next_ev < len(ev_list) and ev_list[next_ev][0] <= t:
            et, text, tone = ev_list[next_ev]
            with view.lock:
                view.events.append({"wall": wall0 + et / 1000.0, "text": text, "tone": tone})
                if text.startswith("QNX guard killed") or text.startswith("QNX guard stopped"):
                    view.guard_mode = "notrunning"   # SLM's word replaces the view's own "not running"
            next_ev += 1

    # pre-roll: the log before the first frame, the guard read every 0.25 s as the live view does
    t = t_from - PRE_ROLL_MS
    while t < t_from:
        advance(t, True)
        t += 250.0

    chrome = Chrome(find_chrome(a.chrome))
    httpd = serve_page()
    out = os.path.abspath(a.out)
    ff = None
    try:
        chrome.call("Page.enable")
        chrome.call("Emulation.setDeviceMetricsOverride", width=1920, height=1080, deviceScaleFactor=1, mobile=False)
        chrome.call("Page.addScriptToEvaluateOnNewDocument", source=PRELUDE)
        chrome.call("Page.navigate", url=f"http://127.0.0.1:{httpd.server_address[1]}/")
        chrome.wait_event("Page.loadEventFired")
        fonts = chrome.evaluate("document.fonts.ready.then(() => document.fonts.check('800 33px Figtree'))")
        if not fonts:
            print("warning: the Figtree font did not load (no network?); the page falls back to the system font")
        ff = subprocess.Popen(
            ["ffmpeg", "-v", "error", "-y", "-f", "image2pipe", "-framerate", str(fps), "-c:v", "png", "-i", "-",
             "-vf", "scale=out_color_matrix=bt709:out_range=tv,format=yuv420p", "-c:v", "libx264", "-preset", "slow",
             "-crf", str(a.crf), "-r", str(fps), "-colorspace", "bt709", "-color_primaries", "bt709",
             "-color_trc", "bt709", "-color_range", "tv", "-movflags", "+faststart", out],
            stdin=subprocess.PIPE)
        cursor = (-1, 0, 0)
        step = 1000.0 / fps
        started = time.time()
        for i in range(n_frames):
            t = t_from + i * step
            advance(t, True)
            frame, cursor = view.frame(cursor)
            frame["extra"] = extras.at(t) if extras else {}
            chrome.evaluate(f"__step({json.dumps(frame, separators=(',', ':'))}, {t:.3f})")
            png = base64.b64decode(chrome.call("Page.captureScreenshot", format="png", fromSurface=True)["data"])
            ff.stdin.write(png)
            if i % (fps * 5) == 0:
                el = time.time() - started
                print(f"  frame {i + 1}/{n_frames} ({el:.0f} s)", flush=True)
        ff.stdin.close()
        if ff.wait() != 0:
            raise SystemExit("ffmpeg failed")
    finally:
        chrome.close()
        httpd.shutdown()
        if ff and ff.poll() is None:
            ff.kill()
    print(f"wrote {out}: {n_frames} frames, {n_frames / fps:.2f} s")

    if a.sync_json:
        write_sync(a, run, info, check, model, t_from, t_to, n_frames, fmt, wall0, extras)
    return 0


def phone_info(path):
    """The phone clip's creation time (QuickTime's own tags) and length."""
    r = subprocess.run(["ffprobe", "-v", "error", "-show_entries",
                        "format=duration:format_tags=creation_time,com.apple.quicktime.creationdate", "-of", "json", path],
                       capture_output=True, text=True)
    j = json.loads(r.stdout or "{}").get("format", {})
    tags = j.get("tags", {})
    created = tags.get("com.apple.quicktime.creationdate") or tags.get("creation_time")
    when = None
    if created:
        created = created.replace("Z", "+00:00")
        if re.search(r"[+-]\d{4}$", created):
            created = created[:-2] + ":" + created[-2:]
        when = datetime.datetime.fromisoformat(created).timestamp()
    return when, float(j.get("duration", 0) or 0), tags


def write_sync(a, run, info, check, model, t_from, t_to, n_frames, fmt, wall0, extras):
    def both(t):
        return None if t is None else {"mac": fmt(t), "render_s": round((t - t_from) / 1000.0, 3)}

    events = {"resume_qnx": both(run.get("resume_qnx")), "rig_resume": both(run.get("rig_resume")),
              "contact": both(info.get("contact")), "stop_guard": both(info.get("stop")),
              "stop_qnx": both(run.get("stop_qnx")), "rig_halt": both(run.get("rig_halt")),
              "home_rising": both(run.get("home_rising")), "home_raised": both(run.get("home_raised"))}
    slm = []
    for t, comp, what, pid, sig in model.slm_events:
        if t_from <= t <= t_to and what in ("died", "spawned", "ready", "signal"):
            slm.append({"what": f"{comp} {what}" + (f" (signal {sig})" if sig else ""), **both(t)})
    out = {
        "render": os.path.basename(a.out), "fps": a.fps, "frames": n_frames, "duration_s": round(n_frames / a.fps, 3),
        "render_start": {"mac": fmt(t_from), "bridge_ms": round(t_from, 1)},
        "clock": "the Mac's clock, local time; the bridge log's time 0 is " + fmt(0.0),
        "events": events, "slm_events_in_render": slm,
        "guard": {"run": info.get("guard_run"), "result": info.get("result"),
                  "depth_mm": info.get("depth"), "rig_halt": run.get("halt_text"), "rig_halt_mm": run.get("halt_mm"),
                  "depth_check": check},
        "rig_events_meaning": {"rig_resume": "the rig unlatched: LED turns green, the needle starts down",
                               "rig_halt": "the rig halted the needle: LED turns blue (a QNX STOP) or red (its own stop)",
                               "home_rising": "the needle starts rising", "home_raised": "the needle is back at its start"},
    }
    if a.phone:
        created, dur, _tags = phone_info(a.phone)
        ph = {"clip": os.path.basename(a.phone), "duration_s": round(dur, 3),
              "definition": "phone_start_in_render_s is the render's time at the phone clip's first frame: "
                            "in the editor, start the phone clip that many seconds after the render starts "
                            "(a negative value: the phone clip starts first)"}
        if created:
            ph["creation_time"] = datetime.datetime.fromtimestamp(created).astimezone().isoformat()
            ph["first_guess_phone_start_in_render_s"] = round(created - (wall0 + t_from / 1000.0), 3)
            ph["first_guess_note"] = "QuickTime's creation time, whole seconds only, so this guess is good to about 1 s"
        matches = []
        for m in a.phone_match or []:
            name, _, at = m.partition("=")
            ev = events.get(name)
            if ev is None:
                raise SystemExit(f"--phone-match: no event {name} in this run")
            matches.append({"event": name, "phone_s": float(at), "render_s": ev["render_s"],
                            "phone_start_in_render_s": round(ev["render_s"] - float(at), 3)})
        if matches:
            vals = [m["phone_start_in_render_s"] for m in matches]
            mean = sum(vals) / len(vals)
            spread = max(vals) - min(vals) if len(vals) > 1 else 0.0
            ph["matches"] = matches
            ph["phone_start_in_render_s"] = round(mean, 3)
            ph["render_start_in_phone_s"] = round(-mean, 3)
            ph["uncertainty_s"] = round(max(a.phone_uncertainty, spread / 2 + 1.0 / 30), 3)
            if a.phone_note:
                ph["how"] = a.phone_note
        out["phone"] = ph
    with open(a.sync_json, "w") as f:
        json.dump(out, f, indent=2)
        f.write("\n")
    print(f"wrote {a.sync_json}")


def list_runs(log, wall0, instances, a, slm, traces, free_air, fmt):
    """Every run in the bridge's log: when, how it ended at the rig, and what the guard logged."""
    with open(log, "rb") as f:
        resumes = []
        for raw in f:
            if b" RESUME " in raw and b" qnx " in raw:
                t = float(raw.split(b" ", 1)[0])
                if not resumes or t - resumes[-1] > 1500.0:
                    resumes.append(t)
    for r in resumes:
        b = Bridge(read_log(log, r - 2000, r + 70000))
        run = find_run(b, r)
        print(f"{fmt(r)}  bridge {r:12.1f} ms  halt: {run.get('halt_text', '-')} at {run.get('halt_mm', '-')} mm"
              f"{'' if 'home_raised' in run else '  (no needle raised)'}")
    return 0


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", help="the bridge's log")
    p.add_argument("--guest", required=True, help="the folder holding guard.log (and planner.log, slm.txt, trace/)")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--at", help="the run whose RESUME is nearest this Mac clock time, HH:MM:SS[.fff]")
    g.add_argument("--at-ms", type=float, help="...or nearest this bridge log time, in ms")
    g.add_argument("--list", action="store_true", help="list the runs in the log and stop")
    p.add_argument("--out", help="the MP4 to write")
    p.add_argument("--before", type=float, default=3.0, help="seconds shown before the RESUME (default 3)")
    p.add_argument("--after", type=float, default=6.0, help="seconds shown after the needle is raised (default 6)")
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--crf", type=int, default=14, help="x264 quality, lower is better (default 14)")
    p.add_argument("--seconds", type=float, default=20.0, help="seconds of force on the chart (default 20, as live)")
    p.add_argument("--contact-counts", type=float, default=40.0, help="as live_view.py")
    p.add_argument("--contact-smooth", type=int, default=8, help="as live_view.py")
    p.add_argument("--top-mm-s", type=float, default=5.0,
                   help="needle speed at SPEED 100, for depth from the speeds (guard -X; a trace's header overrides it)")
    p.add_argument("--log-start", help="the Mac's clock time at the log's time 0, ISO (default: from the file)")
    p.add_argument("--chrome", help="the Chrome or Chromium program")
    p.add_argument("--dry-run", action="store_true", help="find the run and check the depth; render nothing")
    p.add_argument("--sync-json", help="write the event times and the phone offset here")
    p.add_argument("--phone", help="the phone clip of this run (for --sync-json)")
    p.add_argument("--phone-match", action="append",
                   help="EVENT=SECONDS: an event of this run seen at this time in the phone clip "
                        "(rig_resume, rig_halt, home_rising, home_raised, ...); repeat for more")
    p.add_argument("--phone-uncertainty", type=float, default=0.05, help="seconds, at least (default 0.05)")
    p.add_argument("--phone-note", help="how the phone clip was matched, in words")
    a = p.parse_args()
    if not a.list and not (a.at or a.at_ms is not None):
        p.error("give --at, --at-ms or --list")
    if not a.list and not a.dry_run and not a.out:
        p.error("give --out")
    return render(a)


if __name__ == "__main__":
    sys.exit(main())
