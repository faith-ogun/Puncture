#!/usr/bin/env python3
"""Check the Uno on its own, without QNX: the link, the sensors, and (with --move) the cut-out.

    python3 bridge/uno_check.py                 the link and the sensor readings, 10 s
    python3 bridge/uno_check.py --live          show force, piezo and the stop button 10 times a second
                                                (Ctrl-C ends); the stop button shows as pressed from its
                                                first press until the port is next opened
    python3 bridge/uno_check.py --move          also move the servo about 3 mm and test the cut-out
    python3 bridge/uno_check.py --move --travel 15   the same, moving far enough to see on a bare horn

Stop the bridge first: only one program can hold the port. Opening the port resets the Uno.
--move drives the servo: take the needle out of the skin, or leave the servo unmounted.

What it checks:
  - the Uno says it is ready after the reset;
  - sample lines arrive at about 1,000 a second, with valid checks and no gaps;
  - the Uno's own timing (its stats lines: late ticks, worst lateness, busiest tick);
  - force (A0) and piezo (A1): lowest, highest and mean, so a wiring fault shows;
  - with --move: RESUME and SPEED start the servo; when only garbled lines arrive the Uno halts
    itself about 150 ms after the last valid line (its cut-out); HOME brings the needle back to
    its start (slowly since firmware 2, at 8 mm/s); a garbled STOP is ignored and the next STOP
    halts it.
Standard library only. The protocol is in qnx/include/puncture_dev.h.
"""

import argparse
import os
import select
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bridge import find_port, open_serial, strip_noise  # noqa: E402
from fake_rig import checked, with_check  # noqa: E402

ST_LATCHED, ST_CUTOUT, ST_MOVING, ST_BUTTON, ST_AT_START = 1, 2, 4, 8, 16


class Uno:
    def __init__(self, port, baud):
        self.fd = open_serial(port, baud)
        self.t0 = time.monotonic()
        self.buf = b""
        self.seq = 0
        self.ok = self.failed = self.gaps = 0
        self.last_seq = None
        self.state = None
        self.force = []
        self.piezo = []
        self.comments = []
        self.events = []   # (ms, text)
        self.last_valid_sent = None

    def now(self):
        return (time.monotonic() - self.t0) * 1000.0

    def send(self, cmd, arg=0, garble=False):
        self.seq += 1
        line = with_check(f"N {self.seq} {cmd} {arg}")
        if garble:  # change one digit of the check, as a garbled line would arrive
            line = line[:-2] + ("0" if line[-2] != "0" else "1") + "\n"
        os.write(self.fd, line.encode())
        if not garble:
            self.last_valid_sent = self.now()

    def pump(self, ms, on_sample=None):
        end = time.monotonic() + ms / 1000.0
        while True:
            left = end - time.monotonic()
            if left <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], min(left, 0.005))
            if not r:
                continue
            self.buf += os.read(self.fd, 4096)
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line, _ = strip_noise(raw.decode(errors="replace").strip("\r"))
                if line.startswith("#"):
                    self.comments.append((self.now(), line[1:].strip()))
                elif line.startswith("F "):
                    text = checked(line)
                    if text is None:
                        self.failed += 1
                        continue
                    p = text.split()
                    if len(p) != 6:
                        self.failed += 1
                        continue
                    self.ok += 1
                    seq, force, piezo, st = int(p[1]), int(p[3]), int(p[4]), int(p[5])
                    if self.last_seq is not None and seq != self.last_seq + 1:
                        self.gaps += 1
                    self.last_seq = seq
                    self.force.append(force)
                    self.piezo.append(piezo)
                    if st != self.state:
                        self.events.append((self.now(), st))
                        self.state = st
                    if on_sample:
                        on_sample(force, piezo, st)

    def until(self, cmd, done, tries=5):
        """Send cmd until the Uno's state shows done(state): a line can be garbled on the way
        (the Uno R3's USB chip garbles about 1 command line in 9). True if it took."""
        for _ in range(tries):
            self.send(cmd)
            self.pump(100)
            if self.state is not None and done(self.state):
                return True
        return False

    def home(self, seconds=6.0):
        """HOME until the Uno reports the needle at its start. Since firmware 2 the needle rises
        at 8 mm/s, so from the 20 mm travel limit it takes 2.5 s; a HOME restated while it rises
        changes nothing. True if it got there."""
        return self.until("HOME", lambda st: st & ST_AT_START, tries=int(seconds * 10))

    def close(self):
        os.close(self.fd)


def describe(st):
    if st is None:
        return "unknown"
    words = []
    if st & ST_LATCHED:
        words.append("latched" + (" by its cut-out" if st & ST_CUTOUT else "")
                     + (" by its stop button" if st & ST_BUTTON else ""))
    else:
        words.append("moving" if st & ST_MOVING else "free, held still")
    if st & ST_AT_START:
        words.append("at its start")
    return ", ".join(words)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", help="the Uno's port (default: the first /dev/cu.usbmodem* or similar)")
    ap.add_argument("--baud", type=int, default=1000000)
    ap.add_argument("--seconds", type=float, default=10.0, help="how long to listen (default 10)")
    ap.add_argument("--live", action="store_true", help="print force and piezo 10 times a second until Ctrl-C")
    ap.add_argument("--move", action="store_true", help="move the servo about 3 mm and test the cut-out")
    ap.add_argument("--travel", type=float, default=2.5,
                    help="with --move: how far to move, in mm of needle travel (default 2.5, at most 15); "
                         "15 turns the servo about 17 degrees, enough to see on a bare horn")
    a = ap.parse_args()

    port = a.port or find_port()
    if not port:
        print("No Uno found: is it plugged in? (no /dev/cu.usbmodem* or /dev/cu.usbserial*)")
        return 2
    try:
        uno = Uno(port, a.baud)
    except OSError as e:
        print(f"Could not open {port}: {e}. Is the bridge or the Arduino IDE's serial monitor using it?")
        return 2
    print(f"Port {port} at {a.baud} baud; the Uno resets now.")
    problems = []

    uno.pump(2500)
    ready = [c for _, c in uno.comments if c.startswith("puncture rig ready")]
    print(("ready:   " + ready[0]) if ready else "ready:   no ready line (is the Puncture sketch uploaded?)")
    if not ready:
        problems.append("no ready line")

    if a.live:
        print("Force (A0) and piezo (A1), 10 times a second. Press the force sensor; tap near the piezo;")
        print("press the stop button. The piezo figure is the highest reading in each tenth of a second,")
        print("so a quick tap shows. Ctrl-C ends.")
        last = [0.0]
        piezo_peak = [0]

        def show(force, piezo, st):
            piezo_peak[0] = max(piezo_peak[0], piezo)
            if time.monotonic() - last[0] >= 0.1:
                last[0] = time.monotonic()
                # Kept to 44 characters so it never wraps, even in the app's narrow Terminal panel:
                # a wrapped line cannot be rewritten in place, and the end of it is lost.
                bar = "#" * (force * 10 // 1024)
                button = "PRESSED" if st & ST_BUTTON else "-"
                print(f"\rforce {force:4d} {bar:<10} piezo {piezo_peak[0]:4d} stop {button:<7}", end="", flush=True)
                piezo_peak[0] = 0
        try:
            while True:
                uno.pump(100, on_sample=show)
        except KeyboardInterrupt:
            print()
        uno.close()
        return 0

    # Count from here: lines left over from before the reset arrive first, and the reset
    # itself restarts the sequence, so neither is a fault in the link.
    n0, f0, bad0, gaps0 = uno.ok, len(uno.force), uno.failed, uno.gaps
    t_listen = time.monotonic()
    uno.pump(a.seconds * 1000.0)
    secs = time.monotonic() - t_listen
    rate = (uno.ok - n0) / secs
    print(f"samples: {uno.ok - n0} in {secs:.1f} s ({rate:.0f} a second); "
          f"check failed: {uno.failed - bad0}; gaps: {uno.gaps - gaps0}")
    if not 950 <= rate <= 1050:
        problems.append(f"sample rate {rate:.0f} a second")
    force, piezo = uno.force[f0:], uno.piezo[f0:]
    if force:
        print(f"force A0: lowest {min(force)}, highest {max(force)}, mean {sum(force) / len(force):.0f}"
              f"   piezo A1: lowest {min(piezo)}, highest {max(piezo)}, mean {sum(piezo) / len(piezo):.0f}")
    stats = [c for _, c in uno.comments if c.startswith("stats")]
    if stats:
        print("Uno:     " + stats[-1])
    print("state:   " + describe(uno.state))

    if a.move:
        travel = max(0.5, min(a.travel, 15.0))
        steps = int(round(travel / 2.5 * 50))   # SPEED 50 = 2.5 mm/s; one line every 20 ms
        print(f"moving the servo: RESUME, SPEED 50 for {steps / 50:.1f} s (about {travel:.1f} mm), then only garbled lines")
        uno.comments.clear()
        uno.home()
        uno.until("RESUME", lambda st: not st & ST_LATCHED)
        for _ in range(steps):
            uno.send("SPEED", 50)
            uno.pump(20)
        moving = bool(uno.state is not None and uno.state & ST_MOVING)
        t_last = uno.last_valid_sent
        for _ in range(20):
            uno.send("SPEED", 50, garble=True)
            uno.pump(20)
        uno.pump(200)
        cut = [t for t, st in uno.events if t > t_last and st & ST_CUTOUT]
        if not moving:
            problems.append("the servo did not start (no moving state)")
            print("move:    did not start")
        elif cut:
            print(f"cut-out: halted {cut[0] - t_last:.0f} ms after the last valid line sent (design: 150 ms after the last"
                  " one that arrives; each of the last lines garbled on the way makes this 20 ms shorter)")
            if not 90 <= cut[0] - t_last <= 200:
                problems.append(f"cut-out after {cut[0] - t_last:.0f} ms")
        else:
            problems.append("no cut-out")
            print("cut-out: none seen")
        home_ok = uno.home()
        print("home:    " + ("back at its start" if home_ok else "NOT at its start"))
        if not home_ok:
            problems.append("HOME did not bring the needle back")
        uno.until("RESUME", lambda st: not st & ST_LATCHED)
        for _ in range(3):
            uno.send("SPEED", 30)
            uno.pump(20)
        uno.send("STOP", garble=True)
        uno.pump(40)
        still_moving = bool(uno.state is not None and uno.state & ST_MOVING)
        stopped = uno.until("STOP", lambda st: st & ST_LATCHED)
        print("stop:    " + ("a garbled STOP was ignored; the next STOP halted it" if still_moving and stopped
                             else f"unexpected (moving after garbled STOP: {still_moving}, latched after STOP: {stopped})"))
        if not (still_moving and stopped):
            problems.append("STOP check")
        uno.home()
        print("Uno said: " + "; ".join(c for _, c in uno.comments if not c.startswith("stats")))

    uno.close()
    print("RESULT:  " + ("all checks passed" if not problems else "check these: " + "; ".join(problems)))
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
