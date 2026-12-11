#!/usr/bin/env python3
"""A stand-in for the Arduino rig, for testing the QNX side with nothing plugged in.

It speaks the same line protocol as the real bridge (see qnx/include/puncture_dev.h):

  port 5601  sends one force sample per millisecond:  F <seq> <rig_ms> <force_raw> <piezo_raw> <rig_state>
             (rig_state bits: 1 latched, 2 halted by the cut-out, 4 moving, 16 at the start,
             32 rising to the start after HOME)
  port 5602  receives needle commands:                N <seq> <CMD> <arg>

QNX (rm_force and rm_needle) connects out to these ports. Inside QEMU the Mac is
10.0.2.2, and QEMU delivers those connections to 127.0.0.1 here.

The simulated phantom is the rig as it measured on 11 Dec 2026 (firmware 2, the 1 kOhm
divider, readings 0..1023): the needle starts above 3 mm silicone skin in a hoop that stands
on the force sensor. In free air the force reads the resting load (0 on the rig). Past first
touch the skin grips the needle and is dragged down with it, so the force climbs for as long
as the needle moves, with no drop: about k * depth^n counts over the resting load (k 175,
n 0.37 fit the rig's two 1 kOhm pushes within about 10%: about 100 at 0.25 mm, 240 at 2 mm,
315 at 5 mm, 395 at 9 mm). The servo moves in small jumps: it holds still until it is
--step-mm behind its command, then jumps to it and hunts for a moment, adding jitter of up to
25 counts. In the first --settle-mm past first touch the hoop settles on the sensor, and the
reading drops to the resting load for 3 to 14 ms at a time, as it did on the rig.

--obstruct-mm puts a hard layer (a coin under the skin) that far past first touch: past it
the force climbs a further --obstruct-k counts per mm. Further down still, the tip would meet
the base plate. A needle that goes more than --nogo-mm past the target depth (--target-mm,
the guard's own default) is a missed stop.

Like the Arduino, the fake rig has its own cut-out: if no command line arrives
for 150 ms, or the command link drops, it halts the needle and latches until RESUME.

HOME (only while halted) raises the needle to the start at 8 mm/s, as firmware 2 does,
reporting rig_state 32 while it rises and 16 once it is up; there it puts fresh skin under it,
which starts the next run. STOP does not interrupt the rise; RESUME cancels it. --vary gives
each run a different skin.

With --serial it plays the Uno itself instead: no TCP ports, the same lines on a
pseudo-terminal (a software serial port), whose path it prints. bridge/bridge.py --port <path>
then carries them to QNX exactly as it will for the real Uno.

Faults, for testing the guard (send the signal to this process):
  SIGUSR1  unplug the force sensor / plug it back in (the reading drops to 0)
  SIGUSR2  pause the force samples / resume them (the link stays up)

Every event is printed with the needle position, and the summary at exit lists
each run: where the tip first touched, how deep past that it was halted and by what,
and how far that is from the target depth.

sim/rig_sim.py builds the on-screen simulator on this file's physics and protocol.
Demonstration model, not for clinical use.
"""

import argparse
import collections
import os
import random
import select
import signal
import socket
import sys
import threading
import time
import tty

CUTOUT_S = 0.150
HUNT_S = 0.25          # how long the servo hunts after a jump
ST_LATCHED, ST_CUTOUT, ST_MOVING, ST_BUTTON, ST_AT_START, ST_RISING = 0x1, 0x2, 0x4, 0x8, 0x10, 0x20


def fletcher16(text):
    """The line check of qnx/include/puncture_dev.h: Fletcher-16 of the text before " *"."""
    a = b = 0
    for byte in text.encode():
        a = (a + byte) % 255
        b = (b + a) % 255
    return (b << 8) | a


def with_check(text):
    return f"{text} *{fletcher16(text):04X}\n"


def checked(line):
    """The text of a line whose " *XXXX" check is valid, or None."""
    if len(line) < 6 or line[-6:-4] != " *":
        return None
    try:
        value = int(line[-4:], 16)
    except ValueError:
        return None
    return line[:-6] if value == fletcher16(line[:-6]) and line[-4:].upper() == line[-4:] else None


def tissue_force(skin, depth):
    """The skin's push, in counts over the resting load, with the tip depth mm past first touch:
    the drag climb, plus the hard layer's climb if there is one and the tip is past it."""
    if depth <= 0:
        return 0.0
    force = skin["k"] * depth ** skin["n"]
    layer = skin.get("layer", 0.0)
    if layer and depth > layer:
        force += skin["layer_k"] * (depth - layer)
    return force


class Phantom:
    """The needle, the skin on its hoop and the force sensor under it.
    Units: mm, mm/s, rig ADC counts (1 kOhm divider)."""

    def __init__(self, a, skin=None, rng=None):
        self.a = a
        self.skin = skin or plain_skin(a)
        self.rng = rng or random.Random()
        self.pos = 0.0        # the servo's command: travel below the start
        self.tip = 0.0        # where the tip really is (the servo moves in jumps)
        self.moved = False
        self.touched = False  # the tip has been past first touch in this run
        self.hunt_left = 0.0
        self.bounce_wait = 0  # ms until a settling dropout starts
        self.bounce_left = 0  # ms of it still to go
        self.peak_force = 0
        self.unplugged = False

    def depth(self):
        """How far past first touch the tip is, mm (negative above the skin)."""
        return self.tip - self.skin["contact"]

    def step(self, dt, speed_pct, rising=False):
        if rising:
            self.pos = max(0.0, self.pos - self.a.home_speed * dt)
            self.tip = min(self.tip, self.pos)    # going up the servo follows (no load to hold it)
        elif speed_pct > 0:
            self.pos += self.a.top_speed * speed_pct / 100.0 * dt
            self.moved = True
            if self.pos - self.tip > self.skin.get("step", self.a.step_mm):
                self.tip = self.pos               # the servo jumps to its command...
                self.hunt_left = HUNT_S           # ...and hunts for a moment
                d = self.depth()
                if 0 < d < self.a.settle_mm and self.rng.random() < 0.7:
                    self.bounce_wait = 1 + self.rng.randrange(10)
            if self.depth() > 0:
                self.touched = True
        return self.reading(dt)

    def skin_force(self, depth):
        """The skin's push over the resting load at depth mm past first touch.
        (sim/rig_sim.py's skins all use this curve, with their own k and n.)"""
        return tissue_force(self.skin, depth)

    def reading(self, dt=0.001):
        a, r = self.a, self.rng
        force = a.baseline + self.skin_force(self.depth())
        plate = self.skin["contact"] + a.plate_mm   # the base plate under the hoop
        if self.tip >= plate:
            force += a.plate_stiffness * (self.tip - plate)
        if self.hunt_left > 0:
            if self.depth() > 0:   # the hunting shows only while the needle is loaded
                force += max(-25.0, min(25.0, r.gauss(0.0, a.jitter)))
            self.hunt_left -= dt
        force += r.gauss(0.0, a.noise)
        if self.bounce_wait > 0:
            self.bounce_wait -= 1
            if self.bounce_wait == 0:
                self.bounce_left = 3 + r.randrange(12)
        if self.bounce_left > 0:
            force = a.baseline + r.gauss(0.0, a.noise)   # the hoop's foot lifts off the sensor
            self.bounce_left -= 1
        force = int(max(0, min(1023, round(force))))
        if self.unplugged:
            force = 0
        piezo = int(max(0, round(r.gauss(2, 1))))
        return force, piezo


def plain_skin(a):
    """The skin the options describe."""
    return {"contact": a.contact_mm, "k": a.drag_k, "n": a.drag_n, "layer": a.obstruct_mm, "layer_k": a.obstruct_k}


class Rig:
    phantom_class = Phantom  # sim/rig_sim.py puts its own skins in

    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.rng = random.Random(a.seed)
        self.ph = self.phantom_class(a, self.next_skin(), self.rng)
        self.speed = 0
        self.latched = True  # starts halted, like the Arduino after power-up
        self.cut_out = False
        self.homing = False
        self.last_line = None  # monotonic time of the last command line
        self.needle_connected = False
        self.events = []
        self.t0 = time.monotonic()
        self.lines_in = 0
        self.samples_out = 0
        self.cutouts = 0
        self.runs = []          # finished runs
        self.run_no = 1
        self.halted_by = None
        self.speed_ignored_said = False
        self.force_paused = False
        self.out_cv = threading.Condition()
        self.outq = collections.deque(maxlen=5000)
        self.force_connected = False

    def log(self, what):
        t = (time.monotonic() - self.t0) * 1000.0
        line = f"[{t:9.1f} ms] pos={self.ph.pos:6.2f} mm  {what}"
        self.events.append(line)
        print(line, flush=True)

    def where(self):
        """The tip's depth past first touch, for the log."""
        d = self.ph.depth()
        return f"tip {d:.2f} mm past first touch" if d > 0 else "tip above the skin"

    # Called with the lock held.
    def halt(self, why):
        if self.latched:
            return  # already halted: QNX restates STOP every 20 ms; keep the first reason, say nothing
        moving = self.speed > 0
        if self.halted_by is None:
            self.halted_by = why if moving else f"{why}, needle already still"
        self.speed = 0
        self.latched = True
        if moving:
            self.log(f"HALT ({why}); {self.where()}")
        else:
            self.log(f"halt ({why}), needle was already still")

    def command(self, cmd, arg):
        with self.lock:
            self.last_line = time.monotonic()
            self.lines_in += 1
            if cmd == "HB":
                return
            if cmd == "STOP":
                self.halt("STOP from QNX")   # does not interrupt a HOME's rise
            elif cmd == "RESUME":
                self.speed_ignored_said = False
                self.latched = False
                self.cut_out = False
                self.halted_by = None
                if self.homing:
                    self.homing = False
                    self.log("home stopped: RESUME")
                self.log("RESUME")
            elif cmd == "HOME":
                if not self.latched or self.speed:
                    self.log("HOME ignored: the needle is not halted")
                    return
                self.start_home()
            elif cmd == "SPEED":
                if self.latched:
                    if not self.speed_ignored_said:  # QNX restates SPEED every 20 ms; say it once
                        self.log(f"SPEED {arg} ignored: latched")
                        self.speed_ignored_said = True
                    return
                arg = max(0, min(100, arg))
                if arg != self.speed:
                    self.log(f"SPEED {arg}" + (" (held still)" if arg == 0 else ""))
                self.speed = arg
            else:
                self.log(f"unknown command {cmd!r}")

    def run_record(self):
        ph, a = self.ph, self.a
        d = ph.depth()
        touched = ph.touched
        layer = ph.skin.get("layer", 0.0)
        return {
            "run": self.run_no, "skin": dict(ph.skin), "contact_at": ph.skin["contact"] if touched else None,
            "halted_at": ph.tip, "depth": d if touched else None,
            "past_target": d - a.target_mm if touched else None,
            "missed": touched and d > a.target_mm + a.nogo_mm,
            "into_layer": d - layer if touched and layer and d > layer else None,
            "halted_by": self.halted_by, "peak": ph.peak_force, "moved": ph.moved,
        }

    def varied_skin(self):
        a, r = self.a, self.rng
        return {
            "contact": a.contact_mm + r.uniform(-1.0, 1.0),
            "k": a.drag_k * r.uniform(0.65, 1.4),
            "n": r.uniform(0.30, 0.46),
            "layer": a.obstruct_mm, "layer_k": a.obstruct_k,
        }

    def next_skin(self):
        """The skin for the next run (at the start, after HOME)."""
        return self.varied_skin() if self.a.vary else plain_skin(self.a)

    # Called with the lock held.
    def start_home(self):
        """HOME: record the run, then raise the needle at 8 mm/s (firmware 2)."""
        if self.homing:
            return  # a HOME restated while the needle rises changes nothing
        if self.ph.moved and not getattr(self.ph, "recorded", False):
            self.runs.append(self.run_record())
            self.ph.recorded = True
        if self.ph.pos <= 0.0:
            self.new_run()
            return
        self.homing = True
        self.log(f"HOME: the needle rises to its start at {self.a.home_speed:g} mm/s")

    # Called with the lock held, when the needle reaches its start.
    def new_run(self):
        self.homing = False
        a = self.a
        skin = self.next_skin()
        unplugged = self.ph.unplugged
        self.ph = self.phantom_class(a, skin, self.rng)
        self.ph.unplugged = unplugged
        self.run_no += 1
        self.halted_by = None
        self.log(f"HOME: needle at its start, fresh skin; run {self.run_no} ({self.describe_skin(skin)})")

    def describe_skin(self, skin):
        text = f"touches at {skin['contact']:.2f} mm, force {skin['k']:.0f} x depth^{skin['n']:.2f}"
        if skin.get("layer"):
            text += f", hard layer {skin['layer']:.1f} mm past first touch"
        return text

    # The faults (SIGUSR1 and SIGUSR2 below; buttons on the simulator's page).
    def toggle_unplug(self):
        with self.lock:
            self.ph.unplugged = not self.ph.unplugged
            self.log("FAULT: force sensor unplugged" if self.ph.unplugged else "force sensor plugged back in")

    def toggle_pause(self):
        self.force_paused = not self.force_paused
        self.log("FAULT: force samples paused" if self.force_paused else "force samples resumed")

    def state_bits(self):
        return ((ST_LATCHED if self.latched else 0) | (ST_CUTOUT if self.cut_out else 0)
                | (ST_MOVING if self.speed > 0 else 0) | (ST_AT_START if self.ph.pos <= 0.0 else 0)
                | (ST_RISING if self.homing else 0))

    def quiet_too_long(self, now):
        """The cut-out's test: no command line for 150 ms, or the command link down."""
        return self.last_line is None or now - self.last_line > CUTOUT_S or not self.needle_connected

    def tick(self, dt):
        """Advance the simulation by dt seconds; return one sample line's values."""
        with self.lock:
            now = time.monotonic()
            if self.speed > 0 and self.quiet_too_long(now):
                self.cut_out = True
                self.cutouts += 1
                self.halt("CUT-OUT: QNX silent for 150 ms")
            ph, a = self.ph, self.a
            was = ph.depth()
            layer = ph.skin.get("layer", 0.0)
            force, piezo = ph.step(dt, 0 if self.latched else self.speed, rising=self.latched and self.homing)
            ph.peak_force = max(ph.peak_force, force)
            d = ph.depth()
            if was <= 0 < d:
                self.log("CONTACT: the tip touches the skin")
            if layer and was <= layer < d:
                self.log(f"HARD LAYER: the tip meets it, {layer:.1f} mm past first touch")
            if was <= a.target_mm + a.nogo_mm < d:
                self.log(f"MISSED STOP: the tip passed the no-go depth ({a.target_mm + a.nogo_mm:.1f} mm past first touch)")
            if self.homing and ph.pos <= 0.0:
                self.new_run()
            return force, piezo


def sim_loop(rig, a, stop):
    """Run the phantom on its own clock, whether or not QNX is listening.

    With the force link down the needle still moves (an unplugged sensor), and
    the samples go nowhere."""
    period = 1.0 / a.rate
    seq = 0
    next_t = time.monotonic()
    while not stop.is_set():
        now = time.monotonic()
        batch = []
        while next_t <= now:
            force, piezo = rig.tick(period)
            rig_ms = int((next_t - rig.t0) * 1000) & 0xFFFFFFFF
            batch.append(with_check(f"F {seq} {rig_ms} {force} {piezo} {rig.state_bits()}"))
            seq = (seq + 1) & 0xFFFFFFFF
            next_t += period
        if batch and not rig.force_paused:
            with rig.out_cv:
                if rig.force_connected:
                    rig.outq.extend(batch)
                    rig.out_cv.notify()
        time.sleep(max(0.0, min(period, next_t - time.monotonic())))


def force_server(rig, a, stop):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((a.bind, a.force_port))
    srv.listen(1)
    srv.settimeout(0.5)
    while not stop.is_set():
        try:
            conn, peer = srv.accept()
        except socket.timeout:
            continue
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        with rig.out_cv:
            rig.outq.clear()
            rig.force_connected = True
        rig.log(f"force link up from {peer[0]}")
        try:
            while not stop.is_set():
                with rig.out_cv:
                    if not rig.outq:
                        rig.out_cv.wait(timeout=0.1)
                    batch = list(rig.outq)
                    rig.outq.clear()
                if batch:
                    conn.sendall("".join(batch).encode())
                    rig.samples_out += len(batch)
        except OSError as e:
            rig.log(f"force link down ({e.__class__.__name__})")
        finally:
            with rig.out_cv:
                rig.force_connected = False
                rig.outq.clear()
            conn.close()
    srv.close()


def needle_server(rig, a, stop):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((a.bind, a.needle_port))
    srv.listen(1)
    srv.settimeout(0.5)
    while not stop.is_set():
        try:
            conn, peer = srv.accept()
        except socket.timeout:
            continue
        conn.settimeout(0.5)
        with rig.lock:
            rig.needle_connected = True
            rig.log(f"needle link up from {peer[0]}")
        buf = b""
        try:
            while not stop.is_set():
                try:
                    data = conn.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = checked(line.decode(errors="replace").rstrip("\r"))
                    parts = text.split() if text is not None else ["?"]
                    if len(parts) == 4 and parts[0] == "N":
                        try:
                            rig.command(parts[2], int(parts[3]))
                        except ValueError:
                            rig.log(f"bad line {line!r}")
                    elif parts:
                        rig.log(f"bad line {line!r}")
        except OSError:
            pass
        finally:
            conn.close()
            with rig.lock:
                rig.needle_connected = False
                rig.log("needle link down")
    srv.close()


def serial_link(rig, a, stop, master):
    """Play the Uno's USB port on a pseudo-terminal: samples out, command lines in.

    Like a USB serial port with nobody reading, samples that cannot be written are dropped."""
    os.set_blocking(master, False)
    buf = b""
    pending = b"# puncture rig ready: fake rig on a pseudo-terminal, latched until RESUME\n"
    while not stop.is_set():
        with rig.out_cv:
            if not rig.outq:
                rig.out_cv.wait(timeout=0.002)
            batch = list(rig.outq)
            rig.outq.clear()
        if batch:
            pending += "".join(batch).encode()
            rig.samples_out += len(batch)
        if pending:
            try:
                n = os.write(master, pending)
                pending = pending[n:]
            except BlockingIOError:
                pass
            except OSError:
                pending = b""
            if len(pending) > 64 * 1024:
                pending = b""  # nobody is reading the port
        try:
            r, _, _ = select.select([master], [], [], 0)
            data = os.read(master, 4096) if r else b""
        except OSError:
            data = b""
        buf += data
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = checked(line.decode(errors="replace").rstrip("\r"))
            parts = text.split() if text is not None else ["?"]
            if len(parts) == 4 and parts[0] == "N":
                try:
                    rig.command(parts[2], int(parts[3]))
                except ValueError:
                    rig.log(f"bad line {line!r}")
            elif parts:
                rig.log(f"bad line {line!r}")


def build_parser(description=None):
    """The fake rig's options; sim/rig_sim.py adds its own to the same set."""
    p = argparse.ArgumentParser(description=description or __doc__.splitlines()[0])
    p.add_argument("--bind", default="127.0.0.1")
    p.add_argument("--force-port", type=int, default=5601)
    p.add_argument("--needle-port", type=int, default=5602)
    p.add_argument("--rate", type=float, default=1000.0, help="samples per second")
    p.add_argument("--top-speed", type=float, default=5.0, help="mm/s at SPEED 100 (the sketch's)")
    p.add_argument("--home-speed", type=float, default=8.0, help="mm/s while HOME raises the needle (firmware 2)")
    p.add_argument("--contact-mm", type=float, default=4.0, help="needle travel to first touch (about 31.5 to 36 on the rig)")
    p.add_argument("--drag-k", type=float, default=175.0, help="force over the resting load 1 mm past first touch, counts")
    p.add_argument("--drag-n", type=float, default=0.37, help="the drag climb's power: force = k * depth^n")
    p.add_argument("--step-mm", type=float, default=0.3, help="the servo's dead band: it jumps when this far behind")
    p.add_argument("--jitter", type=float, default=7.0, help="counts (sd, at most 25) while the servo hunts after a jump")
    p.add_argument("--settle-mm", type=float, default=0.8,
                   help="the hoop settles on the sensor within this depth: dropouts of 3 to 14 ms (0 = none)")
    p.add_argument("--obstruct-mm", type=float, default=0.0, help="a hard layer this far past first touch (0 = none)")
    p.add_argument("--obstruct-k", type=float, default=400.0, help="counts per mm into the hard layer")
    p.add_argument("--target-mm", type=float, default=5.0, help="the guard's target depth past contact (for the summary)")
    p.add_argument("--nogo-mm", type=float, default=1.0, help="depth past the target that counts as a missed stop")
    p.add_argument("--plate-mm", type=float, default=27.0, help="travel past first touch to the base plate")
    p.add_argument("--plate-stiffness", type=float, default=900.0, help="counts per mm into the base plate")
    p.add_argument("--baseline", type=float, default=0.0, help="the resting reading (0 on the rig)")
    p.add_argument("--noise", type=float, default=1.0, help="standard deviation, counts")
    p.add_argument("--vary", action="store_true", help="a different skin for each run (seeded by --seed)")
    p.add_argument("--seed", type=int, default=None)
    p.add_argument("--status", type=float, default=0.0, help="print a status line every N seconds (0 = off)")
    p.add_argument("--serial", action="store_true",
                   help="play the Uno on a pseudo-terminal instead of TCP (for testing bridge/bridge.py)")
    return p


def start_threads(rig, a, stop):
    """Start the simulation and its link to QNX: the two TCP ports, or with --serial the
    pseudo-terminal. Returns the threads and, with --serial, the port's path."""
    threads = [threading.Thread(target=sim_loop, args=(rig, a, stop), daemon=True)]
    port = None
    if a.serial:
        master, slave = os.openpty()
        tty.setraw(slave)  # no echo or line editing, like a real serial port; kept open so the port lives
        rig.pty = (master, slave)
        rig.force_connected = rig.needle_connected = True
        port = os.ttyname(slave)
        threads.append(threading.Thread(target=serial_link, args=(rig, a, stop, master), daemon=True))
    else:
        threads += [
            threading.Thread(target=force_server, args=(rig, a, stop), daemon=True),
            threading.Thread(target=needle_server, args=(rig, a, stop), daemon=True),
        ]
    for t in threads:
        t.start()
    return threads, port


def print_summary(rig, a, title="fake rig summary"):
    with rig.lock:
        runs = rig.runs + ([rig.run_record()] if rig.ph.moved and not getattr(rig.ph, "recorded", False) else [])
    print(f"\n--- {title} ---")
    print(f"samples sent: {rig.samples_out}, command lines received: {rig.lines_in}, cut-outs: {rig.cutouts}")
    touched = missed = 0
    worst = None
    for r in runs:
        if r["depth"] is None:
            print(f"run {r['run']}: no contact; needle halted at {r['halted_at']:.2f} mm ({r['halted_by'] or 'not moving'})")
            continue
        touched += 1
        missed += r["missed"]
        if r["halted_by"] is not None:
            worst = r["past_target"] if worst is None else max(worst, r["past_target"])
        layer = f"; {r['into_layer']:.2f} mm into the hard layer" if r["into_layer"] is not None else ""
        print(f"run {r['run']}: contact at {r['contact_at']:.2f} mm; halted {r['depth']:.3f} mm past it "
              f"({r['past_target']:+.3f} mm from the {a.target_mm:g} mm target) by {r['halted_by']}{layer}"
              f"{'; MISSED STOP' if r['missed'] else ''}")
    print(f"runs {len(runs)}: contact in {touched}; missed stops (past {a.target_mm + a.nogo_mm:.1f} mm) {missed}; "
          f"deepest halt {'-' if worst is None else f'{worst:+.3f} mm from the target'}")


def main():
    a = build_parser().parse_args()
    if a.seed is not None:
        random.seed(a.seed)

    rig = Rig(a)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGUSR1, lambda *_: rig.toggle_unplug())
    signal.signal(signal.SIGUSR2, lambda *_: rig.toggle_pause())
    threads, port = start_threads(rig, a, stop)
    if a.serial:
        rig.log(f"fake Uno on serial port {port}")
    else:
        rig.log(f"fake rig listening on {a.bind}:{a.force_port} (force) and {a.bind}:{a.needle_port} (needle)")
    last_status = time.monotonic()
    while not stop.is_set():
        time.sleep(0.1)
        if a.status and time.monotonic() - last_status >= a.status:
            last_status = time.monotonic()
            with rig.lock:
                rig.log(f"status speed={rig.speed} latched={rig.latched} lines_in={rig.lines_in} samples_out={rig.samples_out}")
    for t in threads:
        t.join(timeout=1.0)

    print_summary(rig, a)
    return 0


if __name__ == "__main__":
    sys.exit(main())
