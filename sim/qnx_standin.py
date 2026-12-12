#!/usr/bin/env python3
"""A test stand-in for QNX's side of the rig link, for testing the simulator without QEMU.

    python3 sim/qnx_standin.py [--runs 3] [--force-port 5601] [--needle-port 5602]

It is not Puncture's guard and makes no decision for the real rig. On QNX the guard
(qnx/guard), rm_force, rm_needle and the AI planner do this work; this file only speaks
the same line protocol (qnx/include/puncture_dev.h) so the simulator, the fake rig and
the bridge can be tested on a Mac with no QNX running. It connects out to the force and
needle ports, as rm_force and rm_needle do from inside QEMU, and for each run:

  HOME, waits for the needle at its start (the rig raises it at 8 mm/s), measures the
  resting load over 256 samples;
  RESUME (again every 100 ms, up to 5 times, while the rig stays latched);
  restates its command every 20 ms (STOP while latched, SPEED n while running), as rm_needle does;
  asks 80% in free air, 40% once touching, slowing to 10% over the last 1.2 mm before the
  target depth (a fixed rule in place of the AI planner);
  holds still while the force data is stale (25 ms) or below the resting load (unplugged);
  STOPs on a copy of qnx/guard/rules.c's rules with the guard's defaults: contact when the
  force, smoothed over 8 samples, clears the resting load by 40; then the target depth (5 mm
  past contact), the force ceiling (600), an obstruction (the running peak of the force rising
  more than 300 counts per mm over 0.5 mm of travel, from 1 mm past contact), the signal lost
  after contact (under 15 counts for more than 100 ms, from 2 mm past contact); before
  contact, no skin within reach (no contact by 57 mm of travel); or 45 s without a stop, or
  the rig halting the needle itself.

Standard library only.
"""

import argparse
import collections
import os
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "bridge"))
from fake_rig import checked, with_check  # noqa: E402

ST_LATCHED, ST_CUTOUT, ST_MOVING, ST_BUTTON, ST_AT_START, ST_RISING = 1, 2, 4, 8, 16, 32


class Rules:
    """The stop rules of qnx/guard/rules.c (without the give, which is off there by default),
    on the rig's own clock. Counts are raw readings through the 1 kOhm divider."""

    def __init__(self, baseline, depth_mm=5.0, force_limit=600, obstruct_slope=300.0, window_mm=0.5,
                 obstruct_from_mm=1.0, lost_counts=15.0, lost_ms=100, lost_from_mm=2.0, smooth_n=8,
                 contact_delta=40.0, reach_mm=57.0):
        self.baseline = baseline
        self.depth_mm, self.force_limit = depth_mm, force_limit
        self.obstruct_slope, self.window_mm, self.obstruct_from_mm = obstruct_slope, window_mm, obstruct_from_mm
        self.lost_counts, self.lost_ms, self.lost_from_mm = lost_counts, lost_ms, lost_from_mm
        self.contact_delta, self.reach_mm = contact_delta, reach_mm
        self.ring = collections.deque(maxlen=smooth_n)
        self.smoothed = baseline
        self.touching = False
        self.contact_travel = 0.0
        self.press = 0.0
        self.env = baseline
        self.slope = 0.0
        self.hist = collections.deque(maxlen=256)   # (depth, running peak), 0.01 mm apart
        self.low_since = None
        self.fired = set()

    def env_at(self, q):
        after = None
        for p, e in reversed(self.hist):
            if p <= q:
                if after is None:
                    return e
                span = after[0] - p
                return e + ((q - p) / span if span > 0 else 0.0) * (after[1] - e)
            after = (p, e)
        return after[1] if after else self.env

    def once(self, name):
        if name in self.fired:
            return None
        self.fired.add(name)
        return name

    def travel(self, travel):
        """The depth checks alone (rules_travel in rules.c), for travel that has moved on since the
        last sample: the target depth after contact; before it, no skin within reach. At rest the
        sensor reads 0, so an unplugged sensor looks like free air; the reach stops that needle."""
        if not self.touching:
            return ["noskin"] if self.reach_mm > 0 and travel > self.reach_mm and self.once("noskin") else []
        self.press = max(0.0, travel - self.contact_travel)
        return ["target"] if self.press >= self.depth_mm and self.once("target") else []

    def feed(self, rig_ms, force, travel):
        """Returns a list of what this sample revealed: "contact", "target", "ceiling", "obstruction",
        "lost", "noskin"."""
        out = []
        self.ring.append(force)
        s = sum(self.ring) / len(self.ring)
        self.smoothed = s
        if force >= self.force_limit and self.once("ceiling"):
            out.append("ceiling")
        if not self.touching:
            if s < self.baseline + self.contact_delta:
                return out + self.travel(travel)
            self.touching = True
            self.contact_travel = travel
            self.env = s
            out.append("contact")
        out += self.travel(travel)
        self.env = max(self.env, s)
        if self.hist and self.press < self.hist[-1][0] + 0.01:
            self.hist[-1] = (self.hist[-1][0], self.env)
        else:
            self.hist.append((self.press, self.env))
        w = self.window_mm
        if self.press >= self.obstruct_from_mm + w:
            self.slope = (self.env - self.env_at(self.press - w)) / w
            if self.slope > self.obstruct_slope and self.once("obstruction"):
                out.append("obstruction")
        if self.press >= self.lost_from_mm and force < self.baseline + self.lost_counts:
            if self.low_since is None:
                self.low_since = rig_ms
            if ((rig_ms - self.low_since) & 0xFFFFFFFF) > self.lost_ms and self.once("lost"):
                out.append("lost")
        else:
            self.low_since = None
        return out


class StandIn:
    def __init__(self, host="127.0.0.1", force_port=5601, needle_port=5602, air=80, fast=40, slow=10, cap=40,
                 depth_mm=5.0, top_mm_s=5.0, run_s=45.0, log=None):
        self.host, self.force_port, self.needle_port = host, force_port, needle_port
        self.air, self.fast, self.slow, self.cap = air, fast, slow, cap
        self.depth_mm, self.top_mm_s, self.run_s = depth_mm, top_mm_s, run_s
        self.say = log or (lambda text: print(f"stand-in: {text}", flush=True))
        self.lock = threading.Lock()
        self.inbox = collections.deque()             # samples not yet judged: (rig_ms, force, state)
        self.recent = collections.deque(maxlen=256)  # the newest forces, for the resting load
        self.latest = None                           # (arrival, state) of the newest sample
        self.bad_lines = 0
        self.seq = 0
        self.latched = True
        self.speed = 0
        self.last_send = 0.0
        self.stopping = threading.Event()
        self.link_lost = False
        self.force_sock = self.needle_sock = None

    # ---- the link ----
    def connect(self, timeout=10.0):
        end = time.monotonic() + timeout
        for name in ("force", "needle"):
            port = self.force_port if name == "force" else self.needle_port
            while True:
                try:
                    s = socket.create_connection((self.host, port), timeout=1.0)
                    break
                except OSError:
                    if time.monotonic() > end:
                        raise
                    time.sleep(0.2)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            setattr(self, f"{name}_sock", s)
        self.force_sock.settimeout(0.2)
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._heartbeat, daemon=True).start()
        self.send("STOP")

    def close(self):
        self.stopping.set()
        for s in (self.force_sock, self.needle_sock):
            if s:
                try:
                    s.close()
                except OSError:
                    pass

    def _reader(self):
        try:
            self._read_lines()
        finally:
            self.link_lost = True

    def _read_lines(self):
        buf = b""
        while not self.stopping.is_set():
            try:
                data = self.force_sock.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            buf += data
            now = time.monotonic()
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").rstrip("\r")
                if not line or line.startswith("#"):
                    continue
                text = checked(line)
                parts = text.split() if text else []
                if len(parts) != 6 or parts[0] != "F":
                    self.bad_lines += 1
                    continue
                _, rig_ms, force, _, st = (int(x) for x in parts[1:])
                with self.lock:
                    self.inbox.append((rig_ms, force, st))
                    self.recent.append(force)
                    self.latest = (now, st)

    def send(self, cmd, arg=0):
        with self.lock:
            line = with_check(f"N {self.seq} {cmd} {arg}")
            self.seq += 1
            self.last_send = time.monotonic()
            if cmd == "STOP":
                self.latched, self.speed = True, 0
            elif cmd == "RESUME":
                self.latched, self.speed = False, 0
            elif cmd == "SPEED":
                self.speed = arg
        try:
            self.needle_sock.sendall(line.encode())
        except OSError:
            pass

    def _heartbeat(self):
        while not self.stopping.is_set():
            time.sleep(0.005)
            if time.monotonic() - self.last_send >= 0.020:
                with self.lock:
                    latched, speed = self.latched, self.speed
                if latched:
                    self.send("STOP")
                else:
                    self.send("SPEED", speed)

    # ---- one run ----
    def home(self):
        """HOME until the rig reports the needle at its start; returns the resting load.
        Up to 12 s: the Uno (firmware 2) raises the needle at 8 mm/s, about 5.6 s from 45 mm.
        HOME is sent again only while the rig says it is neither at its start nor rising
        (a HOME garbled on the way)."""
        for _ in range(80):
            if self.link_lost:
                break
            st = self.latest[1] if self.latest else 0
            if st & ST_AT_START:
                break
            if not st & ST_RISING:
                self.send("HOME")
            time.sleep(0.15)
        time.sleep(0.35)
        with self.lock:
            recent = list(self.recent)
        return sum(recent) / len(recent) if recent else 0.0

    def run_once(self):
        """One run, from HOME to the stop. Returns what stopped it and a few figures."""
        baseline = self.home()
        rules = Rules(baseline, depth_mm=self.depth_mm)
        with self.lock:
            self.inbox.clear()
        self.send("RESUME")
        t_start = t_resume = last_t = time.monotonic()
        resumes, holds, held, running_seen, low, travel = 1, 0, False, False, 0, 0.0
        result = None
        while result is None:
            time.sleep(0.001)
            now = time.monotonic()
            if self.link_lost:
                result = "link to the rig lost"
                break
            with self.lock:
                fresh = list(self.inbox)
                self.inbox.clear()
                latest = self.latest
            if self.speed > 0 and not self.latched:
                travel += self.speed / 100.0 * self.top_mm_s * (now - last_t)
            last_t = now
            stops = []
            halt_state = None
            for rig_ms, force, st in fresh:
                for ev in rules.feed(rig_ms, force, travel):
                    if ev == "contact":
                        self.say(f"contact at force {rules.smoothed:.0f} (resting {baseline:.0f}): depth counts from here")
                    else:
                        stops.append(ev)
                low = low + 1 if baseline > 40 and force < baseline - 40 else 0
                if not st & ST_LATCHED:
                    running_seen = True
                elif running_seen and halt_state is None:
                    halt_state = st
            stops += rules.travel(travel)   # travel moved on since the last sample
            stale = latest is None or now - latest[0] > 0.025
            st = latest[1] if latest else 0
            if not running_seen and st & ST_LATCHED and not stale and now - t_resume > 0.1:
                # The RESUME was lost on the way, or the rig's stop button holds it.
                if st & ST_BUTTON or resumes >= 5:
                    result = "rig did not start"
                else:
                    self.send("RESUME")
                    resumes += 1
                    t_resume = now
                continue
            if halt_state is not None and not stops:
                why = "cut-out" if halt_state & ST_CUTOUT else "stop button" if halt_state & ST_BUTTON else "latched"
                result = f"rig halted it ({why})"
            elif stops:
                order = ["lost", "ceiling", "obstruction", "noskin", "target"]   # the guard's order (guard.c)
                result = {"lost": "signal lost after contact", "ceiling": "force ceiling", "obstruction": "obstruction",
                          "noskin": "no skin within reach", "target": "target depth reached"}[min(stops, key=order.index)]
            elif now - t_start > self.run_s:
                result = "run too long"
            elif stale or low >= 3:
                if not held:
                    holds += 1
                    self.say("HOLD: " + ("force data stale" if stale else "force below the resting load"))
                held = True
                if self.speed != 0:
                    self.send("SPEED", 0)
            else:
                if held:
                    self.say("fault cleared: advancing")
                held = False
                if not rules.touching:
                    want = self.air
                else:
                    left = self.depth_mm - rules.press   # 40% down to 10% over the last 1.2 mm
                    want = self.fast if left >= 1.2 else self.slow if left <= 0.4 else \
                        self.slow + round((self.fast - self.slow) * (left - 0.4) / 0.8)
                    want = min(want, self.cap)
                if want != self.speed:
                    self.send("SPEED", want)
        self.send("STOP")
        return {"reason": result, "baseline": baseline, "contact": rules.touching, "press_mm": rules.press,
                "force": rules.smoothed, "slope": rules.slope, "holds": holds, "resumes": resumes,
                "bad_lines": self.bad_lines}


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--force-port", type=int, default=5601)
    p.add_argument("--needle-port", type=int, default=5602)
    p.add_argument("--runs", type=int, default=3, help="runs in a row (0 = until Ctrl-C)")
    p.add_argument("--gap", type=float, default=1.0, help="seconds between runs")
    a = p.parse_args()
    q = StandIn(a.host, a.force_port, a.needle_port)
    try:
        q.connect()
    except OSError as e:
        print(f"stand-in: cannot reach the rig on {a.host}:{a.force_port}/{a.needle_port}: {e}")
        return 2
    q.say(f"linked to {a.host}:{a.force_port} (force) and {a.host}:{a.needle_port} (needle)")
    counts = collections.Counter()
    n = 0
    try:
        while a.runs == 0 or n < a.runs:
            n += 1
            r = q.run_once()
            counts[r["reason"]] += 1
            if q.link_lost:
                q.say("the rig closed the link; stopping")
                break
            q.say(f"run {n}: {r['reason']}; resting {r['baseline']:.0f}, "
                  + (f"{r['press_mm']:.2f} mm past contact, force {r['force']:.0f}, slope {r['slope']:.0f} counts/mm"
                     if r["contact"] else "no contact") + f", {r['holds']} hold(s)")
            time.sleep(a.gap)
    except KeyboardInterrupt:
        pass
    q.send("STOP")
    q.say(f"{n} runs: " + ", ".join(f"{k} {v}" for k, v in counts.most_common()))
    q.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
