#!/usr/bin/env python3
"""The rig simulator: the Uno and the needle rig on screen, for running Puncture with no hardware.

    python3 sim/rig_sim.py            then open http://127.0.0.1:8600

It replaces only the Arduino Uno and the physical rig. QNX, in QEMU, still makes every
decision through the same bridge and the same line protocol as with the real Uno
(qnx/include/puncture_dev.h):

  default    plays the Uno on a pseudo-terminal (a software serial port) and starts
             bridge/bridge.py on it, so QNX reaches the simulated Uno exactly as it
             reaches the real one: 10.0.2.2:5601 and :5602 inside QEMU, the bridge on the Mac
  --no-bridge   the same, but prints the port and leaves the bridge to you
  --tcp      no bridge: listens on the two ports itself, as bridge/fake_rig.py does

The physics and the protocol are bridge/fake_rig.py's. On top of them this file adds
what the real Uno has and the fake rig does not (arduino/puncture_rig/puncture_rig.ino):
the stop button (rig_state bit 8), the travel limit (20 mm), the force ceiling (1000
counts), the RGB LED and the LCD; a choice of skin; and faults switched from the page.

The page (sim/page/index.html), served by this program, shows the needle going into
the skin, the force curve with its peak and drop, the piezo's pop, the LED, and when
and why the needle stopped. Every count on it is a count; nothing is timed.

Faults, from the page (and by signal, as with the fake rig, so scripts/fault-tests.sh
can run against the simulator with RIG_PID set to this program's process id):
  unplug the force sensor (SIGUSR1)       the reading drops to 0
  stop the force samples (SIGUSR2)        the link stays up, the samples stop
  QNX goes silent                         command lines from QNX no longer reach the rig
  noisy USB link                          1 command line in 7 garbled, as measured on the
                                          Uno R3 on 10 Dec 2026; the rig drops each one

Standard library only. Demonstration model, not for clinical use.
"""

import collections
import itertools
import json
import os
import random
import signal
import socket
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "bridge"))
import fake_rig  # noqa: E402
from fake_rig import Phantom, Rig  # noqa: E402

PAGE = os.path.join(HERE, "page", "index.html")
BRIDGE = os.path.join(ROOT, "bridge", "bridge.py")

# rig_state bits, as in puncture_dev.h and the sketch
ST_LATCHED, ST_CUTOUT, ST_MOVING, ST_BUTTON, ST_AT_START = 0x1, 0x2, 0x4, 0x8, 0x10

SKINS = {
    "practice": ("Practice skin", "3 mm silicone: the force rises, peaks, and drops sharply when it gives"),
    "soft": ("Soft, no clear peak", "the force rolls over and slides down slowly: no sharp drop to see"),
    "tough": ("Tough, never gives", "the force keeps rising: there is no give to find"),
    "varied": ("Different each run", "practice skin with its depth, stiffness and friction varied per run"),
}

# The rig's halt reasons (fake_rig's own two, and the sketch's others) and their kinds.
HALT_KINDS = (("STOP from QNX", "qnx"), ("CUT-OUT", "cutout"), ("stop button", "button"),
              ("travel limit", "limit"), ("force ceiling", "ceiling"))


def halt_kind(why):
    for prefix, kind in HALT_KINDS:
        if why.startswith(prefix):
            return kind
    return "other"


def make_skin(a, kind):
    """A skin for one run. The practice skin is the fake rig's, so its options still apply."""
    skin = {"contact": a.contact_mm, "stretch": a.break_mm, "peak": a.peak, "friction": a.friction, "kind": kind}
    if kind == "soft":
        # Rises to a lower peak, then the needle slides through over 3 mm: the force falls slowly.
        skin.update(peak=a.peak * 0.55, give_mm=3.0)
    elif kind == "tough":
        # Stiffer and never tears: the force climbs past the guard's limit and the rig's ceiling.
        skin.update(stretch=8.0, peak=1100.0, gives=False)
    return skin


class SimPhantom(Phantom):
    """The fake rig's phantom, with two more kinds of skin and the skin's shape for the drawing."""

    def skin_force(self, depth):
        k = self.skin
        if not k.get("gives", True):
            if depth <= 0:
                return 0.0
            frac = depth / k["stretch"]
            return k["peak"] * (0.6 * frac + 0.4 * frac * frac)
        was = self.punctured
        force = super().skin_force(depth)
        give_mm = k.get("give_mm", 0.0)
        if give_mm > 0 and self.punctured:
            if not was:
                self.click_left = 0  # a slow give makes no pop
            past = depth - k["stretch"]
            force = k["friction"] + (k["peak"] - k["friction"]) * max(0.0, 1.0 - past / give_mm)
        return force

    def tent(self):
        """How far, in mm, the skin is pushed down ahead of the tip (for the drawing)."""
        k = self.skin
        depth = self.pos - k["contact"]
        if depth <= 0:
            return 0.0
        if not k.get("gives", True) or not self.punctured:
            return depth
        give_mm = k.get("give_mm", 0.0)
        if give_mm > 0:
            return max(0.0, k["stretch"] * (1.0 - (depth - k["stretch"]) / give_mm))
        return 0.0


class SimRig(Rig):
    """The fake rig, plus what the real Uno has: stop button, travel limit, force ceiling, LED and LCD."""

    phantom_class = SimPhantom

    def __init__(self, a):
        self.skin_choice = a.skin or ("varied" if a.vary else "practice")
        super().__init__(a)
        self.ph = SimPhantom(a, self.next_skin())
        self.halt_kind = None          # None until the first halt: the Uno's power-up latch
        self.last_halt = None
        self.faults_silent = False
        self.faults_noisy = False
        self.noise_rng = random.Random(a.seed)
        self.counts = collections.Counter()
        self.sim_t = 0.0               # simulated seconds since start
        self.lag0 = 0.0                # the clock's offset at the first tick
        self.grace_until = 0.0         # no cut-out test before this (after this program stalled)
        self.samples = collections.deque(maxlen=int(a.rate * 60))
        self.sample_no = 0
        self.marks = collections.deque(maxlen=300)
        self.mark_no = 0
        self.page_log = collections.deque(maxlen=400)
        self.log_no = 0
        self.cmd_times = collections.deque()
        self.last_cmd = None
        self.last_cmd_at = None
        self.run_started = False       # the needle has moved since the last RESUME
        self.link = {"mode": "tcp" if not a.serial else "bridge" if a.bridge else "serial", "port": None,
                     "bridge": None, "qnx_force": None, "qnx_needle": None}

    # ---- records for the page ----
    def log(self, what):
        super().log(what)
        self.log_no += 1
        self.page_log.append({"no": self.log_no, "t": round(self.sim_t, 3), "text": what})

    def mark(self, kind, **extra):
        self.mark_no += 1
        self.marks.append(dict(no=self.mark_no, t=round(self.sim_t, 3), kind=kind, **extra))

    def describe_skin(self, skin):
        label = SKINS.get(skin.get("kind"), ("Skin", ""))[0]
        if not skin.get("gives", True):
            return f"{label}: touches at {skin['contact']:.2f} mm, never gives"
        return f"{label}: {super().describe_skin(skin)}"

    def next_skin(self):
        if self.skin_choice == "varied":
            return dict(self.varied_skin(), kind="varied")
        return make_skin(self.a, self.skin_choice)

    def run_record(self):
        rec = super().run_record()
        rec["moved"] = getattr(self.ph, "run_ordinal", None)  # runs counted from the first that moved
        same = self.last_halt is not None and rec["moved"] is not None and self.last_halt["run"] == rec["moved"]
        rec["kind"] = self.last_halt["kind"] if same else None
        return rec

    # ---- the rig's behaviour ----
    def halt(self, why):
        was = self.latched
        moving = self.speed > 0
        super().halt(why)
        if not was:
            self.note_halt(halt_kind(why), why, moving)

    # Called with the lock held.
    def note_halt(self, kind, why, moving):
        self.halt_kind = kind
        self.counts["halt_" + kind] += 1
        ph = self.ph
        past = None if ph.puncture_pos is None else ph.pos - ph.puncture_pos
        missed = past is not None and past > self.a.nogo_mm
        if missed and moving:
            self.counts["missed"] += 1
        self.last_halt = {"kind": kind, "why": why, "run": getattr(ph, "run_ordinal", None), "pos": round(ph.pos, 3),
                          "moving": moving, "gave": ph.puncture_pos is not None,
                          "past_give": None if past is None else round(past, 3), "missed": missed,
                          "skin": ph.skin.get("kind", "practice"), "skin_gives": ph.skin.get("gives", True),
                          "t": round(self.sim_t, 3)}
        self.mark("halt", halt=kind, moving=moving)

    def press_button(self):
        """The rig's stop button: halts and latches, as on the Uno (a press overrides an earlier reason)."""
        with self.lock:
            self.counts["button_presses"] += 1
            if not self.latched:
                self.halt("stop button")
            elif self.halt_kind != "button":
                self.halted_by = "stop button, needle already still"
                self.log("stop button pressed: the needle was already still; the rig now reports its button")
                self.note_halt("button", "stop button", False)

    def command(self, cmd, arg):
        if self.faults_silent:
            self.counts["silenced"] += 1
            return
        if self.faults_noisy and self.noise_rng.random() < 1 / 7:
            self.counts["garbled"] += 1  # its check fails on the rig, which drops it
            return
        now = time.monotonic()
        with self.lock:
            self.cmd_times.append(now)
            self.counts["commands"] += 1
            if cmd != "HB":
                self.last_cmd = f"{cmd} {arg}" if cmd == "SPEED" else cmd
                self.last_cmd_at = now
            was_latched = self.latched
        super().command(cmd, arg)
        with self.lock:
            if cmd == "RESUME":
                self.halt_kind = None if not self.latched else self.halt_kind
                if was_latched and not self.latched:
                    self.run_started = False
                    self.mark("resume")

    # Called with the lock held (HOME from QNX).
    def new_run(self):
        super().new_run()
        self.counts["homes"] += 1
        self.mark("home")

    def state_bits(self):
        """As the sketch reports them."""
        s = 0
        if self.latched:
            s |= ST_LATCHED
            if self.halt_kind == "cutout":
                s |= ST_CUTOUT
            if self.halt_kind == "button":
                s |= ST_BUTTON
        elif self.speed > 0:
            s |= ST_MOVING
        if self.ph.pos <= 0.0:
            s |= ST_AT_START
        return s

    def quiet_too_long(self, now):
        # A real Uno never stalls. If this program is held up (a busy Mac), it catches up with a
        # burst of ticks before it has read the command lines that arrived meanwhile: that is
        # not QNX's silence. So the cut-out's test waits until 30 ms after it has caught up.
        if now < self.grace_until:
            return False
        return super().quiet_too_long(now)

    def tick(self, dt):
        now = time.monotonic()
        if self.sim_t == 0.0:
            self.lag0 = (now - self.t0) - dt
        lag = (now - self.t0) - (self.sim_t + dt) - self.lag0  # how far behind the clock this tick is
        if lag > 0.05:
            if now >= self.grace_until:
                self.counts["sim_stalls"] += 1
            self.grace_until = now + 0.03
        force, piezo = super().tick(dt)
        a = self.a
        with self.lock:
            self.sim_t += dt
            ph = self.ph
            if not self.latched and self.speed > 0:
                if not self.run_started:
                    self.run_started = True
                    self.counts["runs"] += 1
                    ph.run_ordinal = self.counts["runs"]
                if force > a.force_ceiling:
                    self.halt("force ceiling")
                elif ph.pos >= a.travel_limit_mm:
                    ph.pos = a.travel_limit_mm
                    self.halt("travel limit")
            if not getattr(ph, "marked_contact", False) and ph.pos > ph.skin["contact"]:
                ph.marked_contact = True
                self.mark("contact")
            if not getattr(ph, "marked_give", False) and ph.punctured:
                ph.marked_give = True
                self.counts["gives"] += 1
                self.mark("give", pop=ph.click_left > 0)
            self.sample_no += 1
            self.samples.append((self.sample_no, round(self.sim_t, 3), force, piezo, round(ph.pos, 3),
                                 self.state_bits(), self.speed, round(ph.tent(), 3)))
        return force, piezo

    # ---- controls from the page ----
    def set_skin(self, kind):
        with self.lock:
            self.skin_choice = kind
            label = SKINS[kind][0]
            if self.latched and self.ph.pos <= 0.0:
                unplugged = self.ph.unplugged
                self.ph = SimPhantom(self.a, self.next_skin())
                self.ph.unplugged = unplugged
                self.log(f"skin changed: {self.describe_skin(self.ph.skin)}")
                return "now"
            self.log(f"skin chosen for the next run: {label} (after the next HOME)")
            return "next run"

    def set_fault(self, name, on):
        if name == "unplug":
            if bool(self.ph.unplugged) != on:
                self.toggle_unplug()
        elif name == "pause":
            if bool(self.force_paused) != on:
                self.toggle_pause()
        elif name == "silent":
            if self.faults_silent != on:
                self.faults_silent = on
                self.log("FAULT: QNX silent: no command line reaches the rig" if on
                         else "QNX heard again: command lines reach the rig")
        elif name == "noisy":
            if self.faults_noisy != on:
                self.faults_noisy = on
                self.log("FAULT: noisy USB link: 1 command line in 7 garbled" if on else "USB link clean again")
        else:
            raise KeyError(name)

    # ---- what the page shows ----
    def led(self):
        """The sketch's show_led(): green moving, amber free but held, blue halted by QNX, red by the rig."""
        if not self.latched:
            return "green" if self.speed > 0 else "amber"
        return "blue" if self.halt_kind in (None, "qnx") else "red"

    def lcd(self, force):
        if not self.latched:
            what = f"MOVING {self.speed}%" if self.speed else "HELD"
        else:
            what = {None: "WAITING FOR QNX", "qnx": "STOPPED BY QNX", "cutout": "CUT-OUT", "button": "STOP BUTTON",
                    "limit": "TRAVEL LIMIT", "ceiling": "FORCE CEILING"}.get(self.halt_kind, "HALTED")
        pos = max(0.0, self.ph.pos)
        return [what[:16], f"F{force:4d} {int(pos):2d}.{int(pos * 10) % 10} mm"]

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            while self.cmd_times and now - self.cmd_times[0] > 1.0:
                self.cmd_times.popleft()
            last = self.samples[-1] if self.samples else None
            force = last[2] if last else 0
            history = [r for r in self.runs if r.get("moved")][-8:]
            current = self.run_record()
            if current["moved"]:
                history = history + [current]
            return {
                "t": round(self.sim_t, 3),
                "latched": self.latched, "speed": self.speed, "pos": round(self.ph.pos, 3),
                "force": force, "bits": self.state_bits(), "led": self.led(), "lcd": self.lcd(force),
                "halt_kind": self.halt_kind, "last_halt": self.last_halt, "run": self.run_no,
                "skin": {"choice": self.skin_choice, "current": self.ph.skin.get("kind", "practice"),
                         "gives": self.ph.skin.get("gives", True)},
                "skins": [{"id": k, "label": v[0], "about": v[1]} for k, v in SKINS.items()],
                "faults": {"unplug": bool(self.ph.unplugged), "pause": bool(self.force_paused),
                           "silent": self.faults_silent, "noisy": self.faults_noisy},
                "counts": dict(self.counts, cutouts=self.cutouts),
                "qnx": {"lines_per_s": len(self.cmd_times), "last_cmd": self.last_cmd,
                        "last_cmd_age": None if self.last_cmd_at is None else round(now - self.last_cmd_at, 1),
                        "force_link": self.force_connected if self.link["mode"] == "tcp" else self.link["qnx_force"],
                        "needle_link": self.needle_connected if self.link["mode"] == "tcp" else self.link["qnx_needle"]},
                "link": self.link,
                "limits": {"travel_limit_mm": self.a.travel_limit_mm, "force_ceiling": self.a.force_ceiling,
                           "nogo_mm": self.a.nogo_mm, "contact_mm": self.ph.skin["contact"],
                           "plate_mm": self.a.plate_mm, "cutout_ms": int(fake_rig.CUTOUT_S * 1000)},
                "history": [{"run": r["moved"], "skin": r["skin"].get("kind", "practice"),
                             "gave_at": None if r["gave_at"] is None else round(r["gave_at"], 2),
                             "halted_at": round(r["halted_at"], 2), "halted_by": r["halted_by"], "kind": r.get("kind"),
                             "past_give": None if r["past_give"] is None else round(r["past_give"], 3),
                             "missed": r["missed"], "peak": r["peak"]} for r in history],
            }

    def since(self, sample_no, mark_no, log_no, max_samples=15000):
        """Everything newer than the given counters, for the page's stream."""
        with self.lock:
            n = min(self.sample_no - sample_no, len(self.samples), max_samples)
            samples = list(itertools.islice(reversed(self.samples), n))[::-1] if n > 0 else []
            marks = [m for m in self.marks if m["no"] > mark_no]
            logs = [x for x in self.page_log if x["no"] > log_no]
            return samples, marks, logs, self.sample_no, self.mark_no, self.log_no


# ---------- the web page ----------

def make_handler(rig, stop, a):
    allowed_hosts = {f"127.0.0.1:{a.http_port}", f"localhost:{a.http_port}", f"[::1]:{a.http_port}",
                     f"{a.http_bind}:{a.http_port}"}

    class Handler(BaseHTTPRequestHandler):
        server_version = "PunctureRigSim/1"

        def log_message(self, fmt, *args):
            pass  # no access log

        def host_ok(self):
            # Refuse requests that name another host (DNS rebinding), unless bound to all addresses.
            return a.http_bind in ("0.0.0.0", "::") or self.headers.get("Host", "") in allowed_hosts

        def reply(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if not self.host_ok():
                return self.reply(403, {"error": "unknown host"})
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                with open(PAGE, "rb") as f:
                    return self.reply(200, f.read(), "text/html; charset=utf-8")
            if path == "/api/state":
                return self.reply(200, rig.snapshot())
            if path == "/api/stream":
                return self.stream()
            if path == "/favicon.ico":
                self.send_response(204)
                self.end_headers()
                return None
            return self.reply(404, {"error": "not found"})

        def do_POST(self):
            if not self.host_ok():
                return self.reply(403, {"error": "unknown host"})
            if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                return self.reply(415, {"error": "send JSON"})
            try:
                n = int(self.headers.get("Content-Length", "0"))
                body = json.loads(self.rfile.read(n) or b"{}") if n else {}
            except (ValueError, json.JSONDecodeError):
                return self.reply(400, {"error": "bad JSON"})
            path = self.path.split("?", 1)[0]
            if path == "/api/button":
                rig.press_button()
            elif path == "/api/skin":
                if body.get("skin") not in SKINS:
                    return self.reply(400, {"error": "unknown skin"})
                rig.set_skin(body["skin"])
            elif path == "/api/fault":
                try:
                    rig.set_fault(str(body.get("fault")), bool(body.get("on")))
                except KeyError:
                    return self.reply(400, {"error": "unknown fault"})
            else:
                return self.reply(404, {"error": "not found"})
            return self.reply(200, rig.snapshot())

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            s_no = max(0, rig.sample_no - int(a.rate * 30))
            m_no = max(0, rig.mark_no - 100)
            l_no = max(0, rig.log_no - 80)
            try:
                while not stop.is_set():
                    samples, marks, logs, s_no, m_no, l_no = rig.since(s_no, m_no, l_no)
                    frame = {"samples": [s[1:] for s in samples], "marks": marks, "log": logs,
                             "state": rig.snapshot()}
                    self.wfile.write(b"data: " + json.dumps(frame, separators=(",", ":")).encode() + b"\n\n")
                    self.wfile.flush()
                    time.sleep(1 / 30)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

    return Handler


# ---------- the bridge, as a child ----------

def start_bridge(rig, a, port):
    cmd = [sys.executable, BRIDGE, "--port", port, "--bind", a.bind,
           "--force-port", str(a.force_port), "--needle-port", str(a.needle_port)]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    rig.link["bridge"] = "running"

    def relay():
        for line in proc.stdout:
            line = line.rstrip("\n")
            print(f"bridge | {line}", flush=True)
            if "QNX force link up" in line:
                rig.link["qnx_force"] = True
            elif "QNX force link down" in line:
                rig.link["qnx_force"] = False
            elif "QNX needle link up" in line:
                rig.link["qnx_needle"] = True
            elif "QNX needle link down" in line:
                rig.link["qnx_needle"] = False
            if "link up" in line or "link down" in line or "USB link" in line:
                rig.log("bridge: " + line.split("] ", 1)[-1])
        code = proc.wait()
        rig.link["bridge"] = f"stopped (exit {code})"

    threading.Thread(target=relay, daemon=True).start()
    return proc


def port_free(host, port):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind((host, port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def build_parser():
    p = fake_rig.build_parser(__doc__.splitlines()[0])
    p.set_defaults(serial=True)
    p.add_argument("--tcp", dest="serial", action="store_false",
                   help="listen on the force and needle ports itself, with no bridge (as bridge/fake_rig.py does)")
    p.add_argument("--no-bridge", dest="bridge", action="store_false",
                   help="play the Uno on a pseudo-terminal and print its path; run bridge/bridge.py --port PATH yourself")
    p.add_argument("--http-bind", default="127.0.0.1", help="address for the page (default 127.0.0.1: this Mac only)")
    p.add_argument("--http-port", type=int, default=8600, help="port for the page (default 8600)")
    p.add_argument("--open", action="store_true", help="open the page in the default browser")
    p.add_argument("--skin", choices=list(SKINS), default=None, help="the first skin (default practice; varied with --vary)")
    p.add_argument("--travel-limit-mm", type=float, default=20.0, help="the rig's own travel backstop (the sketch's 20 mm)")
    p.add_argument("--force-ceiling", type=int, default=1000, help="the rig's own force backstop (the sketch's 1000)")
    return p


def main():
    a = build_parser().parse_args()
    if a.skin is None:
        a.skin = "varied" if a.vary else "practice"
    if not a.serial:
        a.bridge = False
    if a.seed is not None:
        random.seed(a.seed)
    need = [a.force_port, a.needle_port] if (not a.serial or a.bridge) else []
    for port in need:
        if not port_free(a.bind, port):
            print(f"Port {port} on {a.bind} is in use: is bridge/bridge.py or bridge/fake_rig.py already running? "
                  "Stop it, or give other ports with --force-port and --needle-port.")
            return 2
    if not port_free(a.http_bind, a.http_port):
        print(f"Port {a.http_port} for the page is in use: give another with --http-port.")
        return 2

    rig = SimRig(a)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGUSR1, lambda *_: rig.toggle_unplug())
    signal.signal(signal.SIGUSR2, lambda *_: rig.toggle_pause())

    httpd = ThreadingHTTPServer((a.http_bind, a.http_port), make_handler(rig, stop, a))
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True).start()

    threads, port = fake_rig.start_threads(rig, a, stop)
    rig.link["port"] = port
    bridge = None
    if a.serial:
        rig.log(f"simulated Uno on serial port {port}")
        if a.bridge:
            bridge = start_bridge(rig, a, port)
            rig.log(f"bridge/bridge.py started on it: QNX connects to {a.bind}:{a.force_port} and :{a.needle_port}")
        else:
            rig.log(f"now run: python3 bridge/bridge.py --port {port}")
    else:
        rig.log(f"simulated rig listening on {a.bind}:{a.force_port} (force) and {a.bind}:{a.needle_port} (needle)")
    url = f"http://{'127.0.0.1' if a.http_bind in ('0.0.0.0', '::') else a.http_bind}:{a.http_port}"
    rig.log(f"the page: {url}")
    if a.open:
        webbrowser.open(url)

    last_status = time.monotonic()
    while not stop.is_set():
        time.sleep(0.1)
        if a.status and time.monotonic() - last_status >= a.status:
            last_status = time.monotonic()
            with rig.lock:
                rig.log(f"status speed={rig.speed} latched={rig.latched} lines_in={rig.lines_in} samples_out={rig.samples_out}")
    httpd.shutdown()
    if bridge is not None:
        bridge.send_signal(signal.SIGINT)
        try:
            bridge.wait(timeout=3)
        except subprocess.TimeoutExpired:
            bridge.kill()
            bridge.wait()
        time.sleep(0.1)  # let the relay print the bridge's summary
    for t in threads:
        t.join(timeout=1.0)
    fake_rig.print_summary(rig, a, "rig simulator summary")
    c = rig.counts
    print(f"halts: by QNX {c['halt_qnx']}, cut-out {c['halt_cutout']}, stop button {c['halt_button']}, "
          f"travel limit {c['halt_limit']}, force ceiling {c['halt_ceiling']}; "
          f"command lines garbled {c['garbled']}, dropped while QNX was silent {c['silenced']}; "
          f"times this program stalled and caught up {c['sim_stalls']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
