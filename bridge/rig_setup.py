#!/usr/bin/env python3
"""Set up the rig on the bench, without QNX: find the skin, set the start, record a push.

    python3 bridge/rig_setup.py find            lower slowly; press the red stop button the moment
                                                the tip touches the skin; the start is then saved
                                                on the Uno 3 mm above that point (--above 3)
    python3 bridge/rig_setup.py nudge --up 2    move the saved start 2 mm up (--down 2: down)
    python3 bridge/rig_setup.py push            one slow recorded push into the skin and back up
    python3 bridge/rig_setup.py home            raise the needle to its start

    find  [--speed 20] [--max 20] [--above 3]
    push  [--speed 20] [--depth 8] [--hold 1]
    every subcommand: [--port /dev/cu.usbmodemXXXX] [--baud 1000000]

SPEED 20 is 1 mm/s; SPEED 100 is 5 mm/s. Depths are estimated as the Uno does it: speed times
time while the Uno reports the needle moving. The Uno's own figure, in its halt comment, is used
wherever it gives one.

Stop the bridge first: only one program can hold the port. Opening the port resets the Uno, and
the servo then goes straight to the start saved on the Uno (firmware 2), so the arm should rest
there; find and nudge leave it there. Every command is confirmed by the Uno's reply, never
assumed: about 1 command line in 7 arrives garbled on this Uno, so each is restated until the
reply comes. ZERO, the set-up command that moves the start, is restated with one fixed sequence
number, and the Uno applies a given number once. On Ctrl-C or any error the tool sends STOP,
restated, before it closes the port; if the needle is below its start it then offers to raise
it slowly (Enter), because the next program to open the port resets the Uno and the servo jumps.

push saves every valid sample to runs/<date>_<time>_push.csv (seq, rig_ms, force, piezo, state,
estimated depth, phase) with a plot beside it, and prints a summary. Its line "Rise, peak and
drop" is a bench check of the signal: yes means the force rose at least 30 counts over the
resting load (the mean of the first 0.5 s), peaked, and fell by at least 20% of that rise within
1.5 mm after the peak, on the force smoothed over 9 samples (about 9 ms). It is not the guard's
give detector (qnx/guard/detector.c), which runs on QNX with its own rule.

Every line it prints fits in 44 characters, for a narrow terminal panel. Standard library, plus
matplotlib for push's plot. The protocol is in qnx/include/puncture_dev.h and
arduino/puncture_rig/puncture_rig.ino.

Demonstration model, not for clinical use.
"""

import argparse
import csv
import datetime
import os
import re
import select
import sys
import textwrap
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bridge import find_port, open_serial, strip_noise  # noqa: E402
from fake_rig import checked, with_check  # noqa: E402

ROOT = os.path.dirname(HERE)
RUNS = os.path.join(ROOT, "runs")

WIDTH = 44
ST_LATCHED, ST_CUTOUT, ST_MOVING, ST_BUTTON, ST_AT_START, ST_RISING = 1, 2, 4, 8, 16, 32
TOP_MM_S = 5.0           # SPEED 100, as in the sketch
HOME_MM_S = 8.0          # HOME's rise, as in the sketch
TRAVEL_LIMIT_MM = 20.0   # the sketch's own limit on travel from the start
SMOOTH = 9               # samples in push's force smoothing

HALT_RE = re.compile(r"halt: (.*) at (\d+)\.(\d) mm")
START_RE = re.compile(r"start set: (\d+) us")


def say(text=""):
    """Print text wrapped to WIDTH characters."""
    for para in str(text).split("\n"):
        for line in textwrap.wrap(para, WIDTH, break_on_hyphens=False) or [""]:
            print(line, flush=True)


def narrow(prog):
    return argparse.HelpFormatter(prog, width=WIDTH)


class Failed(Exception):
    """A step the Uno did not confirm, or refused; the message says which."""


class Uno:
    def __init__(self, port, baud):
        self.fd = open_serial(port, baud)
        self.buf = b""
        self.seq = 0
        self.state = None          # rig_state of the latest valid sample
        self.force = self.piezo = 0
        self.rig_ms = None
        self.comments = []         # every comment since the port opened, in order
        self.speed = 0             # the speed this tool last asked for, for the depth estimate
        self.depth = 0.0           # estimated travel below the start, mm
        self.raising = False       # the latest sample says the needle is rising to its start
        self.pending_zero = None   # depth the needle will be at once a ZERO is applied
        self.last_halt = None      # (reason, depth) from the Uno's latest halt comment
        self.start_us = None
        self.button_deadline = 0.0
        self.record = None         # a list to append samples to, or None
        self.phase = ""

    # ---- the line protocol ----
    def send(self, cmd, arg=0, seq=None):
        if seq is None:
            self.seq += 1
            seq = self.seq
        data = with_check(f"N {seq} {cmd} {arg}").encode()
        while data:
            try:
                data = data[os.write(self.fd, data):]
            except BlockingIOError:
                select.select([], [self.fd], [], 0.05)

    def read_now(self):
        try:
            data = os.read(self.fd, 65536)
        except BlockingIOError:
            return
        if not data:
            raise OSError("the Uno's port closed")
        self.buf += data
        while b"\n" in self.buf:
            raw, self.buf = self.buf.split(b"\n", 1)
            line, _ = strip_noise(raw.decode(errors="replace").strip("\r"))
            if line.startswith("#"):
                self._comment(line[1:].strip())
            elif line.startswith("F "):
                self._sample(line)
        if len(self.buf) > 4096:  # no newline in a long stretch: noise
            self.buf = b""

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return
            r, _, _ = select.select([self.fd], [], [], min(left, 0.005))
            if r:
                self.read_now()

    def _comment(self, text):
        self.comments.append(text)
        m = HALT_RE.match(text)
        if m:
            self.last_halt = (m.group(1), float(f"{m.group(2)}.{m.group(3)}"))
            self.depth = self.last_halt[1]   # the Uno's own figure
        elif START_RE.match(text) and self.pending_zero is not None:
            self.depth = self.pending_zero
            self.pending_zero = None

    def _sample(self, line):
        text = checked(line)
        if text is None:
            return
        p = text.split()
        if len(p) != 6:
            return
        try:
            seq, ms, force, piezo, st = (int(x) for x in p[1:])
        except ValueError:
            return
        if self.rig_ms is not None:
            dt = ((ms - self.rig_ms) & 0xFFFFFFFF) / 1000.0
            if dt < 1.0:  # a longer gap is a reset or a lost stretch: no guessing across it
                if st & ST_MOVING:
                    self.depth += TOP_MM_S * self.speed / 100.0 * dt
                elif st & ST_RISING:
                    self.depth = max(0.0, self.depth - HOME_MM_S * dt)
        if st & ST_AT_START:
            self.depth = 0.0
        self.raising = bool(st & ST_RISING)
        self.rig_ms, self.state, self.force, self.piezo = ms, st, force, piezo
        if self.record is not None:
            self.record.append((seq, ms, force, piezo, st, round(self.depth, 4), self.phase))

    # ---- helpers ----
    def mark(self):
        return len(self.comments)

    def since(self, i, *prefixes):
        for c in self.comments[i:]:
            if c.startswith(prefixes):
                return c
        return None

    def at_start(self):
        return self.state is not None and bool(self.state & ST_AT_START)

    def latched(self):
        return self.state is not None and bool(self.state & ST_LATCHED)

    def wait_ready(self, seconds=4.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pump(0.05)
            line = self.since(0, "puncture rig ready")
            if line:
                self.pump(0.2)   # a few samples, for the state
                return line
        return None

    # ---- commands, each confirmed by the Uno ----
    def resume(self):
        i = self.mark()
        for _ in range(20):   # 1 s
            self.send("RESUME")
            self.pump(0.05)
            if self.since(i, "resume") or (self.state is not None and not self.latched()):
                return
        raise Failed("The Uno did not confirm RESUME.")

    def stop(self, seconds=1.0):
        """STOP until a sample shows the needle latched. True if it did."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send("STOP")
            self.pump(0.02)
            if self.latched():
                self.speed = 0
                self.pump(0.03)   # the halt comment, with the Uno's depth
                return True
        return False

    def safe_stop(self):
        """STOP restated a few times, whatever this tool thinks the rig is doing."""
        for _ in range(5):
            try:
                self.send("STOP")
                self.pump(0.02)
            except (OSError, KeyboardInterrupt):
                pass
        self.speed = 0

    def lower(self, speed, to_mm, status=None):
        """Lower at speed, SPEED restated every 20 ms, until the estimated depth reaches to_mm or
        the Uno halts the needle itself. Returns the Uno's halt comment, or None at to_mm."""
        i = self.mark()
        self.speed = speed
        t0 = time.monotonic()
        next_status = t0 + 0.5
        moved = False
        while True:
            self.send("SPEED", speed)
            self.pump(0.02)
            moved = moved or bool(self.state is not None and self.state & ST_MOVING)
            halt = self.since(i, "halt:")
            if halt:
                return halt
            if self.latched() and (moved or time.monotonic() - t0 > 0.3):
                return "halt: no reason received"
            if self.depth >= to_mm:
                return None
            if status and time.monotonic() >= next_status:
                next_status += 0.5
                status()

    def home(self):
        """HOME until the Uno confirms it, then wait for the needle at its start.
        Returns "raised", or "paused" if the stop button paused the rise. While the Uno says the
        stop button is held, waits up to 10 s for it to be let go."""
        i = self.mark()
        end = time.monotonic() + 1.0
        told, ignored = False, None
        while time.monotonic() < end:
            self.send("HOME")
            self.pump(0.1)
            if self.since(i, "home") or self.at_start() or self.raising:
                return self.wait_raised(i)
            for c in self.comments[i:]:
                if c.startswith("HOME"):
                    ignored = c
                    told = self.wait_for_button(c, told)
                    if told:
                        end = max(end, self.button_deadline)
            i = len(self.comments)
        if ignored:
            raise Failed(f"The Uno said: {ignored}")
        # Comments carry no check, so its reply may have been garbled: the at-start bit decides.
        return self.wait_raised(i)

    def wait_for_button(self, refusal, told):
        """A refusal that mentions the stop button: ask once to let go, and allow 10 s."""
        if told or not ("button" in refusal or "held" in refusal):
            return told
        say("Let go of the stop button.")
        self.button_deadline = time.monotonic() + 10.0
        return True

    def wait_raised(self, i):
        """Wait for the needle at its start after a HOME or ZERO (comment i on). The samples'
        checked bits decide: at the start, or still rising; halted, below the start and no
        longer rising means the stop button paused it. The comments only speed it up."""
        t0 = time.monotonic()
        end = t0 + self.depth / HOME_MM_S + 3.0
        seen_rising = False
        while time.monotonic() < end:
            if self.since(i, "home: needle raised") or self.at_start():
                return "raised"
            if self.since(i, "home paused"):
                return "paused"
            if self.since(i, "home stopped"):
                raise Failed("The rise was cancelled.")
            seen_rising = seen_rising or self.raising
            if self.latched() and not self.raising and (seen_rising or time.monotonic() - t0 > 0.3):
                return "paused"
            self.pump(0.02)
        raise Failed("The needle did not reach its start in time.")

    def zero(self, tenths):
        """ZERO tenths with one fixed seq, restated every 50 ms until "start set". Returns the
        new start in us. A refusal is restated too until the time is up: comments carry no
        check, so one garbled refusal is not the last word. While the Uno says the stop button
        is held, waits up to 10 s for it to be let go."""
        self.seq += 1
        seq = self.seq
        i = self.mark()
        self.pending_zero = tenths / 10.0
        end = time.monotonic() + 1.0
        told, refused = False, None
        try:
            while time.monotonic() < end:
                self.send("ZERO", tenths, seq=seq)
                self.pump(0.05)
                for c in self.comments[i:]:
                    m = START_RE.match(c)
                    if m:
                        return int(m.group(1))
                    if c.startswith("ZERO"):
                        refused = c
                        told = self.wait_for_button(c, told)
                        if told:
                            end = max(end, self.button_deadline)
                i = len(self.comments)
            if refused:
                raise Failed(f"The Uno said: {refused}. The start is unchanged.")
            raise Failed("No reply to ZERO; the start is unchanged.")
        finally:
            self.pending_zero = None   # already used if "start set" came back

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


def halt_reason(uno, halt):
    """(reason, depth) of a halt comment; the state bits settle it if the comment was garbled."""
    uno.pump(0.05)   # the samples after the comment, which carry the halt's state bits
    m = HALT_RE.match(halt or "")
    reason = m.group(1) if m else None
    depth = float(f"{m.group(2)}.{m.group(3)}") if m else uno.depth
    if uno.state is not None and uno.state & ST_BUTTON:
        reason = "stop button"
    elif uno.state is not None and uno.state & ST_CUTOUT:
        reason = "cut-out"
    return reason or "unknown", depth


def offer(uno, prompt):
    """Ask on the terminal: True for Enter, False for Ctrl-C (or no terminal). Keeps reading
    the Uno meanwhile."""
    if not sys.stdin.isatty():
        return False
    say(prompt)
    try:
        while True:
            r, _, _ = select.select([sys.stdin, uno.fd], [], [], 0.05)
            if uno.fd in r:
                uno.read_now()
            if sys.stdin in r:
                sys.stdin.readline()
                return True
    except KeyboardInterrupt:
        say()
        return False


def left_down():
    say("The needle stays where it is. The next "
        "program to open the port resets the Uno, and the servo then goes to its start at "
        "full speed.")


def ensure_raised(uno, result):
    """After a rise: True once the needle is at its start, False if it is left below."""
    while result == "paused":
        say("Raising paused by the stop button.")
        if not offer(uno, "Let go, then Enter: carry on raising. Ctrl-C: leave it."):
            left_down()
            return False
        result = uno.home()
    return True


def stop_and_offer(uno, why):
    """After Ctrl-C or an error: STOP first, then offer a slow rise."""
    uno.safe_stop()
    say(why)
    try:
        uno.pump(0.1)
    except (OSError, KeyboardInterrupt):
        return
    if uno.at_start() or uno.state is None:
        return
    say(f"The needle is about {uno.depth:.1f} mm below its start." if uno.depth >= 0.1
        else "The needle is not at its start.")
    try:
        if offer(uno, "Enter: raise it slowly. Ctrl-C: leave it."):
            if ensure_raised(uno, uno.home()):
                say("The needle is at its start.")
            return
    except KeyboardInterrupt:
        uno.safe_stop()
        say()
    except (Failed, OSError) as e:
        uno.safe_stop()
        say(str(e))
    left_down()


# ---- the subcommands ----
def cmd_find(uno, a):
    limit = min(a.max, TRAVEL_LIMIT_MM)
    say("Press the red stop button the moment the tip touches the skin.")
    uno.resume()
    halt = uno.lower(a.speed, limit,
                     status=lambda: say(f"{uno.depth:5.1f} mm   force {uno.force:4d}"))
    if halt is None:
        if not uno.stop():
            raise Failed("The Uno did not confirm STOP.")
        reason, at = "no touch", uno.depth
    else:
        reason, at = halt_reason(uno, halt)
    if reason == "stop button":
        if at < 0.2:
            say(f"The stop button halted it at {at:.1f} mm, at once. If it was held, let go and run "
                "find again; if the tip already touched, run nudge --up 3 first.")
            ensure_raised(uno, uno.home())
            return 1
        say(f"Touch at {at:.1f} mm below the start.")
        uno.pump(1.0)
        i = uno.mark()
        try:
            start = uno.zero(round(a.above * 10))
        except Failed as e:
            say(str(e))
            say("Raising the needle to its old start.")
            ensure_raised(uno, uno.home())
            return 1
        say(f"Start saved: {start} us. Raising {a.above:g} mm.")
        if not ensure_raised(uno, uno.wait_raised(i)):
            return 1
        say(f"Done: touch at {at:.1f} mm below the old start.")
        say(f"The needle rests {a.above:g} mm above the skin.")
        say(f"Start {start} us, saved on the Uno.")
        return 0
    if reason in ("no touch", "travel limit"):
        say(f"No touch within {limit:g} mm: the needle starts too high. Raising it.")
        ensure_raised(uno, uno.home())
        say("Lower the start, then run find again:")
        say("python3 bridge/rig_setup.py nudge --down N")
        say("(N in mm)")
        return 1
    say(f"The Uno halted the needle: {reason} at {at:.1f} mm. Raising it.")
    ensure_raised(uno, uno.home())
    return 1


def cmd_nudge(uno, a):
    if a.up is not None:
        tenths = round(a.up * 10)
        i = uno.mark()
        start = uno.zero(tenths)
        say(f"Start set: {start} us. Raising {tenths / 10:.1f} mm.")
        if not ensure_raised(uno, uno.wait_raised(i)):
            return 1
        say(f"Start now {start} us: {tenths / 10:.1f} mm higher.")
        say("Saved on the Uno.")
        return 0
    say(f"Lowering the needle {a.down:g} mm at 1 mm/s.")
    uno.resume()
    uno.last_halt = None
    halt = uno.lower(20, a.down)
    if not uno.stop():
        raise Failed("The Uno did not confirm STOP.")
    if halt is not None:
        reason, at = halt_reason(uno, halt)
        say(f"The Uno halted it: {reason} at {at:.1f} mm. The start is unchanged; raising it.")
        ensure_raised(uno, uno.home())
        return 1
    moved = uno.last_halt[1] if uno.last_halt else uno.depth
    start = uno.zero(0)
    say(f"Start now {start} us: {moved:.1f} mm lower.")
    say("Saved on the Uno.")
    return 0


def smooth(values, n):
    """Centred moving average over n samples, shorter at the ends."""
    out, half = [], n // 2
    cum = [0]
    for v in values:
        cum.append(cum[-1] + v)
    for k in range(len(values)):
        lo, hi = max(0, k - half), min(len(values), k + half + 1)
        out.append((cum[hi] - cum[lo]) / (hi - lo))
    return out


def analyse(rows):
    """The summary of push's descent: rows recorded at rest and while lowering."""
    desc = [r for r in rows if r[6] in ("rest", "lower")]
    if len(desc) < 50:
        return None
    t0 = desc[0][1]
    rest = [r[2] for r in desc if (r[1] - t0) & 0xFFFFFFFF < 500]
    baseline = sum(rest) / len(rest)
    f = smooth([r[2] for r in desc], SMOOTH)
    k = max(range(len(f)), key=lambda j: f[j])
    peak, peak_mm = f[k], desc[k][5]
    window = [f[j] for j in range(k, len(desc)) if desc[j][5] <= peak_mm + 1.5]
    fall = peak - min(window)
    rise = peak - baseline
    kp = max(range(len(desc)), key=lambda j: desc[j][3])
    return {
        "baseline": baseline, "peak": peak, "peak_mm": peak_mm, "rise": rise, "fall": fall,
        "fall_pct": 100.0 * fall / rise if rise > 0 else 0.0,
        "piezo": desc[kp][3], "piezo_mm": desc[kp][5],
        "yes": rise >= 30 and fall >= 0.2 * rise,
    }


def plot(rows, s, path, title, subtitle):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, ink2, grid, back = "#191919", "#6b6b6b", "#e7e7e7", "#c4c4c4"
    blue, orange = "#257de0", "#f47230"   # categorical slots 1 and 2
    plt.rcParams.update({"font.size": 15, "axes.edgecolor": ink2, "axes.labelcolor": ink,
                         "xtick.color": ink2, "ytick.color": ink2, "text.color": ink})
    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(7.2, 8.0), dpi=160,
                                   gridspec_kw={"height_ratios": [3, 2]})
    down = [r for r in rows if r[6] in ("rest", "lower")]
    back_path = [r for r in rows if r[6] in ("hold", "raise")]
    for ax, col, colour, name in ((ax1, 2, blue, "Force (counts)"), (ax2, 3, orange, "Piezo (counts)")):
        if back_path:
            ax.plot([r[5] for r in back_path], [r[col] for r in back_path], color=back, lw=1.5,
                    label="hold and rise")
        ax.plot([r[5] for r in down], [r[col] for r in down], color=colour, lw=2.0, label="down")
        ax.set_ylabel(name)
        ax.grid(axis="y", color=grid, lw=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    xmax = max([r[5] for r in rows] + [1.0])

    def mark(ax, x, y, text):
        """A dot with its label beside it, inside the axes (to the right near the left edge)."""
        ax.plot([x], [y], "o", ms=10, color=ink, mec="white", mew=2, zorder=5)
        right = x < 0.35 * xmax
        ax.annotate(text, (x, y), xytext=(12 if right else -12, 0), textcoords="offset points",
                    ha="left" if right else "right", va="center", fontsize=14)

    if s:
        ax1.axhline(s["baseline"], color=ink2, lw=1.2, ls=(0, (4, 3)))
        ax1.annotate(f"resting {s['baseline']:.0f}", (xmax, s["baseline"]), xytext=(0, -6),
                     textcoords="offset points", ha="right", va="top", color=ink2, fontsize=13)
        ax1.axvspan(s["peak_mm"], s["peak_mm"] + 1.5, color="#f2f2f2", zorder=0)
        ax1.text(s["peak_mm"] + 0.75, 0.98, "1.5 mm\nafter", transform=ax1.get_xaxis_transform(),
                 ha="center", va="top", color=ink2, fontsize=12)
        mark(ax1, s["peak_mm"], s["peak"], f"peak {s['peak']:.0f} at {s['peak_mm']:.1f} mm")
        mark(ax2, s["piezo_mm"], s["piezo"], f"highest {s['piezo']} at {s['piezo_mm']:.1f} mm")
    for ax, col in ((ax1, 2), (ax2, 3)):
        lo, hi = min(r[col] for r in rows), max(r[col] for r in rows)
        pad = max(10.0, 0.15 * (hi - lo))
        ax.set_ylim(lo - pad, hi + pad)
    if back_path:
        ax1.legend(frameon=False, fontsize=13, loc="upper left")
    ax2.set_xlabel("Depth below the start (mm, estimated)")
    fig.tight_layout()
    fig.subplots_adjust(top=0.875)
    fig.text(0.06, 0.985, title, ha="left", va="top", fontsize=18, fontweight="bold")
    fig.text(0.06, 0.94, subtitle, ha="left", va="top", fontsize=14, color=ink2)
    fig.savefig(path)
    plt.close(fig)


def cmd_push(uno, a):
    if not uno.at_start():
        say("The needle is not at its start: run home first.")
        return 1
    now = datetime.datetime.now()
    stamp = now.strftime("%Y-%m-%d_%H%M%S")
    mm_s = a.speed * TOP_MM_S / 100.0
    say(f"Push: {a.depth:g} mm at {mm_s:g} mm/s, hold {a.hold:g} s.")
    rows = []
    uno.record, uno.phase, uno.depth = rows, "rest", 0.0
    uno.pump(0.6)
    uno.phase = "lower"
    uno.last_halt = None
    uno.resume()
    halt = uno.lower(a.speed, a.depth,
                     status=lambda: say(f"{uno.depth:5.1f} mm   force {uno.force:4d}"))
    if not uno.stop():
        raise Failed("The Uno did not confirm STOP.")
    if halt is None:
        why, at = "depth reached", (uno.last_halt[1] if uno.last_halt else uno.depth)
    else:
        why, at = halt_reason(uno, halt)
    uno.phase = "hold"
    uno.pump(a.hold)
    uno.phase = "raise"
    raised = ensure_raised(uno, uno.home())
    uno.pump(0.1)
    uno.record = None

    os.makedirs(RUNS, exist_ok=True)
    base = os.path.join(RUNS, f"{stamp}_push")
    with open(base + ".csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["seq", "rig_ms", "force", "piezo", "state", "depth_mm", "phase"])
        w.writerows(rows)
    s = analyse(rows)
    say()
    say("--- push summary ---")
    if s is None:
        say("Too few samples to summarise.")
    else:
        say(f"Resting force  {s['baseline']:5.0f}  (first 0.5 s)")
        say(f"Peak force     {s['peak']:5.0f}  at {s['peak_mm']:.1f} mm")
        say(f"Fall after it  {s['fall']:5.0f}  ({s['fall_pct']:.0f}% of the rise),")
        say("               within 1.5 mm")
        say(f"Piezo highest  {s['piezo']:5d}  at {s['piezo_mm']:.1f} mm")
    say(f"Stopped at {at:.1f} mm: {why}")
    verdict = "yes" if s and s["yes"] else "no"
    say(f"Rise, peak and drop: {verdict}")
    say("(force smoothed over 9 samples; a bench check of the signal, not the guard)")
    rel = os.path.relpath(base, ROOT)
    say(f"Saved {rel}.csv")
    try:
        title = f"Push, {now.strftime('%d %b %Y %H:%M')}"
        sub = f"{mm_s:g} mm/s to {a.depth:g} mm. Rise, peak and drop: {verdict}"
        plot(rows, s, base + ".png", title, sub)
        say(f"Saved {rel}.png")
    except ImportError:
        say("No plot: matplotlib is not installed.")
    return 0 if raised else 1


def cmd_home(uno, a):
    if not ensure_raised(uno, uno.home()):
        return 1
    say("The needle is at its start.")
    return 0


def check_args(a):
    """A complaint about the options, or None."""
    if a.cmd in ("find", "push") and not 1 <= a.speed <= 100:
        return "--speed takes 1 to 100 (20 is 1 mm/s)."
    if a.cmd == "find":
        if not 0 < a.max <= TRAVEL_LIMIT_MM:
            return "--max takes more than 0 and at most 20 mm."
        if not 0 <= a.above <= 30:
            return "--above takes 0 to 30 mm."
    if a.cmd == "push":
        if not 0 < a.depth <= TRAVEL_LIMIT_MM:
            return "--depth takes more than 0 and at most 20 mm."
        if not 0 <= a.hold <= 30:
            return "--hold takes 0 to 30 s."
    if a.cmd == "nudge":
        if a.up is not None and not 0.1 <= a.up <= 30:
            return "--up takes 0.1 to 30 mm."
        if a.down is not None and not 0.1 <= a.down <= TRAVEL_LIMIT_MM:
            return "--down takes 0.1 to 20 mm."
    return None


COMMANDS = {"find": cmd_find, "nudge": cmd_nudge, "push": cmd_push, "home": cmd_home}


def main():
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", help="the Uno's port (default: the first /dev/cu.usbmodem* or similar)")
    common.add_argument("--baud", type=int, default=1000000)
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0], formatter_class=narrow)
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("find", parents=[common], formatter_class=narrow,
                       help="find the skin and save the start above it")
    f.add_argument("--speed", type=int, default=20, help="SPEED 1..100; 20 is 1 mm/s (default 20)")
    f.add_argument("--max", type=float, default=20.0, help="give up after this many mm (default 20)")
    f.add_argument("--above", type=float, default=3.0, help="mm from the skin up to the new start (default 3)")
    n = sub.add_parser("nudge", parents=[common], formatter_class=narrow, help="move the saved start")
    g = n.add_mutually_exclusive_group(required=True)
    g.add_argument("--up", type=float, metavar="MM", help="raise the start this many mm")
    g.add_argument("--down", type=float, metavar="MM", help="lower the start this many mm")
    p = sub.add_parser("push", parents=[common], formatter_class=narrow, help="record one slow push")
    p.add_argument("--speed", type=int, default=20, help="SPEED 1..100; 20 is 1 mm/s (default 20)")
    p.add_argument("--depth", type=float, default=8.0, help="mm below the start (default 8)")
    p.add_argument("--hold", type=float, default=1.0, help="seconds held at the bottom (default 1)")
    sub.add_parser("home", parents=[common], formatter_class=narrow, help="raise the needle to its start")
    a = ap.parse_args()
    complaint = check_args(a)
    if complaint:
        say(complaint)
        return 2

    port = a.port or find_port()
    if not port:
        say("No Uno found: is it plugged in?")
        return 2
    try:
        uno = Uno(port, a.baud)
    except OSError as e:
        say(f"Could not open {port}: {e}. Is the bridge or a serial monitor using it?")
        return 2
    say(f"Port {port}. The Uno resets now.")
    try:
        ready = uno.wait_ready()
        if not ready:
            say("No ready line from the Uno: is the Puncture sketch uploaded?")
            return 2
        fw = re.search(r"firmware (\d+)", ready)
        start = re.search(r"start (\d+) us", ready)
        if not fw or int(fw.group(1)) < 2 or not start:
            say(f"The Uno runs firmware {fw.group(1) if fw else '?'}; this tool needs 2 or later. "
                "Upload arduino/puncture_rig first.")
            return 2
        uno.start_us = int(start.group(1))
        say(f"Uno ready: firmware {fw.group(1)}, start {uno.start_us} us.")
        return COMMANDS[a.cmd](uno, a)
    except KeyboardInterrupt:
        say()
        stop_and_offer(uno, "Ctrl-C: STOP sent.")
        return 130
    except Failed as e:
        stop_and_offer(uno, f"{e} STOP sent.")
        return 1
    except Exception as e:  # anything else: the needle first, then the error
        stop_and_offer(uno, f"Error: {e.__class__.__name__}: {e}. STOP sent.")
        return 1
    finally:
        uno.close()


if __name__ == "__main__":
    sys.exit(main())
