#!/usr/bin/env python3
"""A stand-in for the Arduino rig, for testing the QNX side with nothing plugged in.

It speaks the same line protocol as the real bridge (see qnx/include/puncture_dev.h):

  port 5601  sends one force sample per millisecond:  F <seq> <rig_ms> <force_raw> <piezo_raw> <rig_state>
             (rig_state bits: 1 latched, 2 halted by the cut-out, 4 moving)
  port 5602  receives needle commands:                N <seq> <CMD> <arg>

QNX (rm_force and rm_needle) connects out to these ports. Inside QEMU the Mac is
10.0.2.2, and QEMU delivers those connections to 127.0.0.1 here.

The simulated phantom: the needle starts above silicone skin stretched on a hoop
that stands on the force sensor. As it advances, force stays at the resting load
until the tip touches the skin, rises as the skin stretches, peaks, then drops
sharply when the skin gives (the puncture), with a click on the piezo. Past the
give only the shaft's friction remains. The no-go depth is a set distance past
the give: a needle that goes that far is a missed stop. Much further on the tip
would meet the base plate, where force climbs steeply.

Like the Arduino, the fake rig has its own cut-out: if no command line arrives
for 150 ms, or the command link drops, it halts the needle and latches until RESUME.

HOME (only while halted) raises the needle to the start and puts fresh skin
under it, which starts the next run; --vary gives each run a different skin.

With --serial it plays the Uno itself instead: no TCP ports, the same lines on a
pseudo-terminal (a software serial port), whose path it prints. bridge/bridge.py --port <path>
then carries them to QNX exactly as it will for the real Uno.

Faults, for testing the guard (send the signal to this process):
  SIGUSR1  unplug the force sensor / plug it back in (the reading drops to 0)
  SIGUSR2  pause the force samples / resume them (the link stays up)

Every event is printed with the needle position, and the summary at exit lists
each run: where the skin gave, where the needle halted, and the travel between
them (the overshoot).

sim/rig_sim.py builds the on-screen simulator on this file's physics and protocol.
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


class Phantom:
    """Pin position and the force it feels. Units: mm, mm/s, rig ADC counts."""

    def __init__(self, a, skin=None):
        self.a = a
        self.skin = skin or {"contact": a.contact_mm, "stretch": a.break_mm, "peak": a.peak, "friction": a.friction}
        self.pos = 0.0
        self.punctured = False
        self.puncture_pos = None
        self.peak_force = 0
        self.click_left = 0
        self.unplugged = False

    def step(self, dt, speed_pct):
        self.pos += self.a.top_speed * speed_pct / 100.0 * dt
        return self.reading()

    def skin_force(self, depth):
        """The skin's push, in counts over the resting load, at depth mm past first contact.
        Marks the puncture when the skin gives. (sim/rig_sim.py adds other kinds of skin.)"""
        k = self.skin
        if depth <= 0:
            return 0.0
        if not self.punctured:
            # Skin stretching: force rises with depth, a little faster near the end.
            frac = min(depth / k["stretch"], 1.0)
            force = k["peak"] * (0.6 * frac + 0.4 * frac * frac)
            if depth >= k["stretch"]:
                self.punctured = True
                self.puncture_pos = self.pos
                self.click_left = 15  # ms of piezo click
            return force
        # After the skin gives: only friction on the shaft.
        return k["friction"]

    def reading(self):
        a, k = self.a, self.skin
        depth = self.pos - k["contact"]  # how far past first contact
        force = a.baseline + self.skin_force(depth)
        # The base plate: the tip (or the skin pushed ahead of it) meets it.
        plate = k["contact"] + a.plate_mm
        if self.pos >= plate:
            force += a.plate_stiffness * (self.pos - plate)
        force += random.gauss(0.0, a.noise)
        force = int(max(0, min(1023, round(force))))
        if self.unplugged:
            force = 0
        piezo = int(max(0, random.gauss(4, 2)))
        if self.click_left > 0:
            piezo = 600 + random.randint(0, 200)
            self.click_left -= 1
        return force, piezo


class Rig:
    phantom_class = Phantom  # sim/rig_sim.py puts its own skins in

    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.ph = self.phantom_class(a)
        self.speed = 0
        self.latched = True  # starts halted, like the Arduino after power-up
        self.cut_out = False
        self.last_line = None  # monotonic time of the last command line
        self.needle_connected = False
        self.halt_pos = None
        self.events = []
        self.t0 = time.monotonic()
        self.lines_in = 0
        self.samples_out = 0
        self.stop_after_puncture = None
        self.cutouts = 0
        self.runs = []          # finished runs
        self.run_no = 1
        self.halted_by = None
        self.speed_ignored_said = False
        self.force_paused = False
        self.rng = random.Random(a.seed)
        self.out_cv = threading.Condition()
        self.outq = collections.deque(maxlen=5000)
        self.force_connected = False

    def log(self, what):
        t = (time.monotonic() - self.t0) * 1000.0
        line = f"[{t:9.1f} ms] pos={self.ph.pos:6.2f} mm  {what}"
        self.events.append(line)
        print(line, flush=True)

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
            self.halt_pos = self.ph.pos
            if self.ph.punctured and self.stop_after_puncture is None:
                self.stop_after_puncture = self.ph.pos - self.ph.puncture_pos
                self.log(f"HALT ({why}); {self.stop_after_puncture:.2f} mm after the give")
            else:
                self.log(f"HALT ({why})")
        else:
            self.log(f"halt ({why}), needle was already still")

    def command(self, cmd, arg):
        with self.lock:
            self.last_line = time.monotonic()
            self.lines_in += 1
            if cmd == "HB":
                return
            if cmd == "STOP":
                self.halt("STOP from QNX")
            elif cmd == "RESUME":
                self.speed_ignored_said = False
                self.latched = False
                self.cut_out = False
                self.halted_by = None
                self.log("RESUME")
            elif cmd == "HOME":
                if not self.latched or self.speed:
                    self.log("HOME ignored: the needle is not halted")
                    return
                self.new_run()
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
        past = None if ph.puncture_pos is None else ph.pos - ph.puncture_pos
        return {
            "run": self.run_no, "skin": dict(ph.skin), "gave_at": ph.puncture_pos, "halted_at": ph.pos,
            "past_give": past, "missed": past is not None and past > a.nogo_mm,
            "halted_by": self.halted_by, "peak": ph.peak_force,
        }

    def varied_skin(self):
        a, r = self.a, self.rng
        return {
            "contact": a.contact_mm + r.uniform(-1.0, 1.0),
            "stretch": a.break_mm * r.uniform(0.6, 1.4),
            "peak": a.peak * r.uniform(0.4, 1.4),
            "friction": a.friction * r.uniform(0.5, 1.5),
        }

    def next_skin(self):
        """The skin for the next run (after HOME)."""
        a = self.a
        if a.vary:
            return self.varied_skin()
        return {"contact": a.contact_mm, "stretch": a.break_mm, "peak": a.peak, "friction": a.friction}

    # Called with the lock held.
    def new_run(self):
        rec = self.run_record()
        self.runs.append(rec)
        a = self.a
        skin = self.next_skin()
        unplugged = self.ph.unplugged
        self.ph = self.phantom_class(a, skin)
        self.ph.unplugged = unplugged
        self.run_no += 1
        self.halted_by = None
        self.stop_after_puncture = None
        self.log(f"HOME: needle raised, fresh skin; run {self.run_no} ({self.describe_skin(skin)})")

    def describe_skin(self, skin):
        return f"touches at {skin['contact']:.2f} mm, gives after {skin['stretch']:.2f} mm, rise {skin['peak']:.0f}"

    # The faults (SIGUSR1 and SIGUSR2 below; buttons on the simulator's page).
    def toggle_unplug(self):
        with self.lock:
            self.ph.unplugged = not self.ph.unplugged
            self.log("FAULT: force sensor unplugged" if self.ph.unplugged else "force sensor plugged back in")

    def toggle_pause(self):
        self.force_paused = not self.force_paused
        self.log("FAULT: force samples paused" if self.force_paused else "force samples resumed")

    def state_bits(self):
        return ((1 if self.latched else 0) | (2 if self.cut_out else 0) | (4 if self.speed > 0 else 0)
                | (16 if self.ph.pos <= 0.0 else 0))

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
            was_punctured = self.ph.punctured
            was_touching = self.ph.pos > self.ph.skin["contact"]
            was_past = self.ph.punctured and self.ph.pos - self.ph.puncture_pos > self.a.nogo_mm
            force, piezo = self.ph.step(dt, self.speed)
            self.ph.peak_force = max(self.ph.peak_force, force)
            if not was_touching and self.ph.pos > self.ph.skin["contact"]:
                self.log("CONTACT with the skin")
            if not was_punctured and self.ph.punctured:
                self.log(f"GIVE: the skin gave (peak force {self.ph.peak_force})")
            if self.ph.punctured and not was_past and self.ph.pos - self.ph.puncture_pos > self.a.nogo_mm:
                self.log(f"MISSED STOP: the needle passed the no-go depth ({self.a.nogo_mm:.1f} mm past the give)")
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
    p.add_argument("--top-speed", type=float, default=5.0, help="mm/s at SPEED 100")
    p.add_argument("--contact-mm", type=float, default=4.0, help="needle travel to first contact")
    p.add_argument("--break-mm", type=float, default=3.0, help="skin stretch before it gives")
    p.add_argument("--nogo-mm", type=float, default=3.0, help="travel past the give that counts as a missed stop")
    p.add_argument("--plate-mm", type=float, default=27.0, help="travel past first contact to the base plate")
    p.add_argument("--baseline", type=float, default=80.0)
    p.add_argument("--peak", type=float, default=520.0, help="force rise at puncture, counts")
    p.add_argument("--friction", type=float, default=40.0)
    p.add_argument("--plate-stiffness", type=float, default=900.0, help="counts per mm into the base plate")
    p.add_argument("--vary", action="store_true", help="a different skin for each run (seeded by --seed)")
    p.add_argument("--noise", type=float, default=6.0, help="standard deviation, counts")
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
        runs = rig.runs + ([rig.run_record()] if rig.ph.pos > 0 else [])
    print(f"\n--- {title} ---")
    print(f"samples sent: {rig.samples_out}, command lines received: {rig.lines_in}, cut-outs: {rig.cutouts}")
    gave = halted_after = missed = 0
    worst = 0.0
    for r in runs:
        if r["gave_at"] is None:
            print(f"run {r['run']}: no give; needle halted at {r['halted_at']:.2f} mm ({r['halted_by'] or 'not moving'})")
            continue
        gave += 1
        if r["halted_by"] is not None:
            halted_after += 1
            worst = max(worst, r["past_give"])
        missed += r["missed"]
        print(f"run {r['run']}: skin gave at {r['gave_at']:.2f} mm (peak {r['peak']}); halted {r['past_give']:.3f} mm "
              f"past the give by {r['halted_by']}{'; MISSED STOP' if r['missed'] else ''}")
    print(f"runs {len(runs)}: the skin gave in {gave}; missed stops (past {a.nogo_mm:.1f} mm) {missed}; "
          f"furthest travel past a give {worst:.3f} mm")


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
