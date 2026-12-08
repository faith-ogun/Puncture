#!/usr/bin/env python3
"""A stand-in for the Arduino rig, for testing the QNX side with nothing plugged in.

It speaks the same line protocol as the real bridge (see qnx/include/puncture_dev.h):

  port 5601  sends one force sample per millisecond:  F <seq> <rig_ms> <force_raw> <piezo_raw>
  port 5602  receives needle commands:                N <seq> <CMD> <arg>

QNX (rm_force and rm_needle) connects out to these ports. Inside QEMU the Mac is
10.0.2.2, and QEMU delivers those connections to 127.0.0.1 here.

The simulated phantom: the pin starts above a film stretched over a cup. As it
advances, force stays at the baseline until the tip touches the film, rises as
the film stretches, peaks, then drops sharply when the film gives (the puncture),
with a click on the piezo. Further on, the tip reaches the bottom of the cup,
where force climbs steeply: that is the overshoot the guard exists to prevent.

Like the Arduino, the fake rig has its own cut-out: if no command line arrives
for 150 ms, or the command link drops, it halts the pin and latches until RESUME.

Every event is printed with the pin position, and the summary at exit gives the
travel between puncture and halt (the overshoot).
"""

import argparse
import collections
import random
import signal
import socket
import sys
import threading
import time

CUTOUT_S = 0.150


class Phantom:
    """Pin position and the force it feels. Units: mm, mm/s, rig ADC counts."""

    def __init__(self, a):
        self.a = a
        self.pos = 0.0
        self.punctured = False
        self.puncture_pos = None
        self.peak_force = 0
        self.click_left = 0

    def step(self, dt, speed_pct):
        self.pos += self.a.top_speed * speed_pct / 100.0 * dt
        return self.reading()

    def reading(self):
        a = self.a
        depth = self.pos - a.contact_mm  # how far past first contact
        if depth <= 0:
            force = a.baseline
        elif not self.punctured:
            # Film stretching: force rises with depth, a little faster near the end.
            frac = min(depth / a.break_mm, 1.0)
            force = a.baseline + a.peak * (0.6 * frac + 0.4 * frac * frac)
            if depth >= a.break_mm:
                self.punctured = True
                self.puncture_pos = self.pos
                self.click_left = 15  # ms of piezo click
        else:
            # After the film gives: only friction on the shaft, until the cup bottom.
            force = a.baseline + a.friction
            if self.pos >= a.bottom_mm:
                force += a.bottom_stiffness * (self.pos - a.bottom_mm)
        force += random.gauss(0.0, a.noise)
        force = int(max(0, min(1023, round(force))))
        piezo = int(max(0, random.gauss(4, 2)))
        if self.click_left > 0:
            piezo = 600 + random.randint(0, 200)
            self.click_left -= 1
        return force, piezo


class Rig:
    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.ph = Phantom(a)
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
        moving = self.speed > 0
        self.speed = 0
        self.latched = True
        if moving:
            self.halt_pos = self.ph.pos
            if self.ph.punctured and self.stop_after_puncture is None:
                self.stop_after_puncture = self.ph.pos - self.ph.puncture_pos
                self.log(f"HALT ({why}); {self.stop_after_puncture:.2f} mm after puncture")
            else:
                self.log(f"HALT ({why})")
        else:
            self.log(f"halt ({why}), pin was already still")

    def command(self, cmd, arg):
        with self.lock:
            self.last_line = time.monotonic()
            self.lines_in += 1
            if cmd == "HB":
                return
            if cmd == "STOP":
                self.halt("STOP from QNX")
            elif cmd == "RESUME":
                self.latched = False
                self.cut_out = False
                self.log("RESUME")
            elif cmd == "SPEED":
                if self.latched:
                    self.log(f"SPEED {arg} ignored: latched")
                    return
                arg = max(0, min(100, arg))
                if arg != self.speed:
                    self.log(f"SPEED {arg}")
                self.speed = arg
            else:
                self.log(f"unknown command {cmd!r}")

    def tick(self, dt):
        """Advance the simulation by dt seconds; return one sample line's values."""
        with self.lock:
            now = time.monotonic()
            if self.speed > 0 and (self.last_line is None or now - self.last_line > CUTOUT_S or not self.needle_connected):
                self.cut_out = True
                self.cutouts += 1
                self.halt("CUT-OUT: QNX silent for 150 ms")
            was_punctured = self.ph.punctured
            was_touching = self.ph.pos > self.a.contact_mm
            was_bottom = self.ph.pos >= self.a.bottom_mm
            force, piezo = self.ph.step(dt, self.speed)
            self.ph.peak_force = max(self.ph.peak_force, force)
            if not was_touching and self.ph.pos > self.a.contact_mm:
                self.log("CONTACT with the film")
            if not was_punctured and self.ph.punctured:
                self.log(f"PUNCTURE: the film gave (peak force {self.ph.peak_force})")
            if not was_bottom and self.ph.pos >= self.a.bottom_mm:
                self.log("BOTTOM: the pin reached the cup floor (overshoot)")
            return force, piezo


def sim_loop(rig, a, stop):
    """Run the phantom on its own clock, whether or not QNX is listening.

    With the force link down the pin still moves (an unplugged sensor), and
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
            batch.append(f"F {seq} {rig_ms} {force} {piezo}\n")
            seq = (seq + 1) & 0xFFFFFFFF
            next_t += period
        if batch:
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
                    parts = line.decode(errors="replace").split()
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


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--bind", default="127.0.0.1")
    p.add_argument("--force-port", type=int, default=5601)
    p.add_argument("--needle-port", type=int, default=5602)
    p.add_argument("--rate", type=float, default=1000.0, help="samples per second")
    p.add_argument("--top-speed", type=float, default=5.0, help="mm/s at SPEED 100")
    p.add_argument("--contact-mm", type=float, default=4.0, help="pin travel to first contact")
    p.add_argument("--break-mm", type=float, default=3.0, help="film stretch before it gives")
    p.add_argument("--bottom-mm", type=float, default=12.0, help="pin travel to the cup floor")
    p.add_argument("--baseline", type=float, default=80.0)
    p.add_argument("--peak", type=float, default=520.0, help="force rise at puncture, counts")
    p.add_argument("--friction", type=float, default=40.0)
    p.add_argument("--bottom-stiffness", type=float, default=900.0, help="counts per mm past the floor")
    p.add_argument("--noise", type=float, default=6.0, help="standard deviation, counts")
    p.add_argument("--seed", type=int, default=None)
    p.add_argument("--status", type=float, default=0.0, help="print a status line every N seconds (0 = off)")
    a = p.parse_args()
    if a.seed is not None:
        random.seed(a.seed)

    rig = Rig(a)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    threads = [
        threading.Thread(target=sim_loop, args=(rig, a, stop), daemon=True),
        threading.Thread(target=force_server, args=(rig, a, stop), daemon=True),
        threading.Thread(target=needle_server, args=(rig, a, stop), daemon=True),
    ]
    for t in threads:
        t.start()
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

    print("\n--- fake rig summary ---")
    print(f"samples sent: {rig.samples_out}, command lines received: {rig.lines_in}, cut-outs: {rig.cutouts}")
    if rig.ph.punctured:
        print(f"puncture at {rig.ph.puncture_pos:.2f} mm, peak force {rig.ph.peak_force}")
        if rig.stop_after_puncture is not None:
            print(f"pin halted {rig.stop_after_puncture:.2f} mm after the puncture")
        print(f"reached the cup floor: {'YES' if rig.ph.pos >= a.bottom_mm else 'no'}")
    else:
        print(f"no puncture; pin at {rig.ph.pos:.2f} mm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
