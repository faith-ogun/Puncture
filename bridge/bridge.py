#!/usr/bin/env python3
"""The bridge: carries lines between the Arduino's USB serial port and QNX. It makes no decisions.

    python3 bridge/bridge.py [--port /dev/cu.usbmodemXXXX] [--status 2] [--log FILE]

QNX runs in QEMU on this Mac. rm_force and rm_needle connect out to 10.0.2.2:5601 and
10.0.2.2:5602, which QEMU delivers to 127.0.0.1 here. The bridge listens on those two ports and:

  rig -> QNX   every "F ..." sample line from the USB port goes to rm_force (port 5601), unchanged;
               "# ..." comment lines from the rig are printed here (QNX would ignore them anyway)
  QNX -> rig   every line rm_needle sends (port 5602) goes to the USB port, unchanged

It adds nothing, drops nothing it can deliver and never sends a command of its own. Every line
carries a check (" *XXXX", see puncture_dev.h) that the far end verifies; the bridge does not
look at it, so a line garbled anywhere on the way, including inside the Uno R3's USB chip, is
dropped by whichever end receives it. When it is
not running, or a link breaks, the rig's own cut-out halts the needle within 150 ms: no command
reaches the Uno, and the Uno stops waiting. When the USB link is down, the bridge closes both QNX
connections, so QNX learns at once that the rig is gone (both programs reconnect by themselves).

Standard library only. Opening the port resets the Uno, which then says "# puncture rig ready".
The rig's protocol is in qnx/include/puncture_dev.h; the sketch is arduino/puncture_rig.
bridge/fake_rig.py --serial plays the Uno on a pseudo-terminal, for testing with nothing plugged in.
"""

import argparse
import array
import collections
import fcntl
import glob
import os
import select
import signal
import socket
import sys
import termios
import threading
import time
import tty

IOSSIOSPEED = 0x80045402  # macOS: set any baud rate (_IOW('T', 2, speed_t)), as pyserial does


def strip_noise(line):
    """Drop junk in front of a line. Opening the port resets the Uno, and bytes caught mid-reset
    arrive as junk (some of it printable) in front of its first line ("# puncture rig ready").
    The reset can also cut a sample line short, with the ready line joined on ("F 24890 2490# puncture
    rig ready"). A sample line never holds "#", so a "#" anywhere starts a comment; otherwise the
    line is cut at its first "F ". Returns the rest and how many characters went."""
    i = line.find("#")
    if i > 0:
        return line[i:], i
    if not line or line.startswith(("F ", "#")):
        return line, 0
    i = line.find("F ")
    if i > 0:
        return line[i:], i
    return line, 0


def find_port():
    for pattern in ("/dev/cu.usbmodem*", "/dev/cu.usbserial*", "/dev/cu.wchusbserial*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return None


def open_serial(path, baud):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    attrs[2] |= termios.CLOCAL | termios.CREAD
    standard = getattr(termios, f"B{baud}", None)
    if standard is not None:
        attrs[4] = attrs[5] = standard
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    if standard is None and sys.platform == "darwin":
        try:
            fcntl.ioctl(fd, IOSSIOSPEED, array.array("i", [baud]), 1)
        except OSError as e:
            if not os.path.basename(path).startswith("ttys"):  # a pseudo-terminal has no speed
                raise OSError(f"could not set {baud} baud on {path}: {e}") from e
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


class Bridge:
    def __init__(self, a):
        self.a = a
        self.t0 = time.monotonic()
        self.lock = threading.Lock()
        self.serial_fd = None
        self.serial_path = None
        self.force_conn = None
        self.needle_conn = None
        self.out_cv = threading.Condition()
        self.outq = collections.deque(maxlen=5000)  # about 5 s of samples, if QNX falls behind
        self.logf = open(a.log, "a", buffering=1) if a.log else None
        # counters
        self.samples_in = 0
        self.samples_out = 0
        self.samples_dropped = 0
        self.comments = 0
        self.other_in = 0
        self.noise_chars = 0
        self.commands_out = 0
        self.last_sample = ""
        self.usb_opens = 0

    def say(self, what):
        t = (time.monotonic() - self.t0) * 1000.0
        print(f"[{t:9.1f} ms] {what}", flush=True)

    def record(self, direction, line):
        if self.logf:
            self.logf.write(f"{(time.monotonic() - self.t0) * 1000.0:.1f} {direction} {line}\n")

    def drop_qnx_links(self, why):
        with self.lock:
            conns = [c for c in (self.force_conn, self.needle_conn) if c]
        for c in conns:
            try:
                c.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if conns:
            self.say(f"closed the QNX links: {why}")

    # ---- USB serial ----
    def serial_loop(self, stop):
        buf = b""
        while not stop.is_set():
            if self.serial_fd is None:
                path = self.a.port or find_port()
                if not path:
                    time.sleep(0.5)
                    continue
                try:
                    fd = open_serial(path, self.a.baud)
                except OSError as e:
                    self.say(f"USB port {path}: {e}")
                    time.sleep(1.0)
                    continue
                with self.lock:
                    self.serial_fd, self.serial_path = fd, path
                self.usb_opens += 1
                buf = b""
                self.say(f"USB link open: {path} at {self.a.baud} baud")
            try:
                r, _, _ = select.select([self.serial_fd], [], [], 0.2)
                if not r:
                    continue
                data = os.read(self.serial_fd, 4096)
                if not data:
                    raise OSError("end of file")
            except OSError as e:
                self.say(f"USB link lost ({e})")
                with self.lock:
                    fd, self.serial_fd = self.serial_fd, None
                try:
                    os.close(fd)
                except OSError:
                    pass
                self.drop_qnx_links("the USB link is down")
                time.sleep(0.5)
                continue
            buf += data
            batch = []
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line, junk = strip_noise(raw.decode(errors="replace").strip("\r"))
                self.noise_chars += junk
                if line.startswith("F "):
                    self.samples_in += 1
                    self.last_sample = line
                    batch.append(line + "\n")
                elif line.startswith("#"):
                    self.comments += 1
                    self.say(f"rig {line}")
                    self.record("rig#", line)
                elif line:
                    self.other_in += 1
            if len(buf) > 4096:  # no newline in a long stretch: noise on the line
                buf = b""
            if batch:
                if self.logf:
                    for line in batch:
                        self.record("rig", line.rstrip("\n"))
                with self.out_cv:
                    if self.force_conn is not None:
                        if len(self.outq) + len(batch) > self.outq.maxlen:
                            self.samples_dropped += len(self.outq) + len(batch) - self.outq.maxlen
                        self.outq.extend(batch)
                        self.out_cv.notify()

    def write_serial(self, data):
        with self.lock:
            fd = self.serial_fd
        if fd is None:
            return False
        try:
            view = memoryview(data)
            while view:
                try:
                    n = os.write(fd, view)
                    view = view[n:]
                except BlockingIOError:
                    select.select([], [fd], [], 0.05)
            return True
        except OSError:
            return False

    # ---- QNX side ----
    def listener(self, port):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.a.bind, port))
        srv.listen(1)
        srv.settimeout(0.5)
        return srv

    def accept(self, srv, stop, name):
        """Wait for QNX to connect; refuse while the USB link is down."""
        while not stop.is_set():
            try:
                conn, peer = srv.accept()
            except socket.timeout:
                continue
            with self.lock:
                usb_up = self.serial_fd is not None
            if not usb_up:
                conn.close()  # QNX retries; the rig is not there to talk to yet
                continue
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.say(f"QNX {name} link up from {peer[0]}")
            return conn
        return None

    def force_loop(self, stop):
        srv = self.listener(self.a.force_port)
        while not stop.is_set():
            conn = self.accept(srv, stop, "force")
            if conn is None:
                break
            with self.out_cv:
                self.outq.clear()
                self.force_conn = conn
            try:
                while not stop.is_set():
                    with self.out_cv:
                        if not self.outq:
                            self.out_cv.wait(timeout=0.1)
                        batch = list(self.outq)
                        self.outq.clear()
                    if batch:
                        conn.sendall("".join(batch).encode())
                        self.samples_out += len(batch)
                    elif conn.fileno() == -1:
                        break
                    else:
                        r, _, _ = select.select([conn], [], [], 0)
                        if r and not conn.recv(1, socket.MSG_PEEK):
                            break  # QNX closed it
            except OSError:
                pass
            finally:
                with self.out_cv:
                    self.force_conn = None
                    self.outq.clear()
                conn.close()
                self.say("QNX force link down")
        srv.close()

    def needle_loop(self, stop):
        srv = self.listener(self.a.needle_port)
        while not stop.is_set():
            conn = self.accept(srv, stop, "needle")
            if conn is None:
                break
            with self.lock:
                self.needle_conn = conn
            conn.settimeout(0.5)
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
                    if b"\n" in buf:
                        lines, buf = buf.rsplit(b"\n", 1)
                        out = lines + b"\n"
                        if not self.write_serial(out):
                            break
                        n = out.count(b"\n")
                        self.commands_out += n
                        if self.logf:
                            for line in lines.split(b"\n"):
                                self.record("qnx", line.decode(errors="replace"))
            except OSError:
                pass
            finally:
                with self.lock:
                    self.needle_conn = None
                conn.close()
                self.say("QNX needle link down (the rig's cut-out halts the needle within 150 ms if it was moving)")
        srv.close()


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--port", help="the Arduino's USB serial port (default: the first /dev/cu.usbmodem* or similar)")
    p.add_argument("--baud", type=int, default=1000000)
    p.add_argument("--bind", default="127.0.0.1")
    p.add_argument("--force-port", type=int, default=5601)
    p.add_argument("--needle-port", type=int, default=5602)
    p.add_argument("--status", type=float, default=0.0, help="print a status line every N seconds (0 = off)")
    p.add_argument("--log", help="append every line, both ways, with the Mac's time in ms, to this file")
    a = p.parse_args()

    b = Bridge(a)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    threads = [threading.Thread(target=f, args=(stop,), daemon=True) for f in (b.serial_loop, b.force_loop, b.needle_loop)]
    for t in threads:
        t.start()
    b.say(f"bridge listening on {a.bind}:{a.force_port} (force) and {a.bind}:{a.needle_port} (needle); "
          f"USB port {a.port or 'auto'}")
    last, last_in = time.monotonic(), 0
    while not stop.is_set():
        time.sleep(0.1)
        if a.status and time.monotonic() - last >= a.status:
            now = time.monotonic()
            rate = (b.samples_in - last_in) / (now - last)
            last, last_in = now, b.samples_in
            b.say(f"status: USB {'up' if b.serial_fd is not None else 'down'}, {rate:.0f} samples/s in; "
                  f"QNX force link {'up' if b.force_conn else 'down'}, needle link {'up' if b.needle_conn else 'down'}; "
                  f"latest: {b.last_sample or '-'}")
    for t in threads:
        t.join(timeout=1.0)
    print("\n--- bridge summary ---")
    print(f"samples from the rig: {b.samples_in}, sent to QNX: {b.samples_out}, dropped (QNX too slow): {b.samples_dropped}")
    print(f"commands from QNX to the rig: {b.commands_out}; rig comments: {b.comments}; other rig lines: {b.other_in}; "
          f"USB opens: {b.usb_opens}; junk characters dropped: {b.noise_chars}")


if __name__ == "__main__":
    main()
