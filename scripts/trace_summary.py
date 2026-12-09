#!/usr/bin/env python3
"""Summarise a QNX kernel trace of Puncture (traceprinter text, from scripts/qnx-trace.sh).

    python3 scripts/trace_summary.py <trace.txt>

Prints, for Puncture's programs:
  - each one's process IDs, and how many times the kernel put its threads on a CPU;
  - who sent messages to whom (a message's sender is the thread running on that CPU);
  - a timeline in order: the guard's, planner's and rm_needle's own words (user events 100,
    200 and 300),
    programs started and destroyed during the trace, and any security check the kernel
    refused, with the number of guard ticks and planner messages between one entry and the next.

A guard tick is one timer pulse received by the guard (its tick thread wakes on a pulse every
period); its threads go on the CPU more often than that, since each tick waits for replies
from rm_force and rm_needle. A program "started" has a PROCCREATE event in the trace; the
programs already running when the trace began are only named in it.

It reports order and counts, never times: this QNX runs in software emulation on a Mac, so
its timing describes the Mac, and the QNX licence forbids publishing QNX benchmarks.

traceprinter writes each CPU's buffers in turn, so events are put back in time order from
their cycle counts (each CPU's TIME events give the high 32 bits; the low 32 bits roll over).
"""
import re
import sys
from collections import Counter, defaultdict

PUNCTURE = ("rm_force", "rm_needle", "guard", "planner", "guardctl", "secpol_probe")
SHOWN_STARTS = PUNCTURE + ("slay",)
EV = re.compile(r"^t:0x([0-9a-f]+) CPU:(\d+) (\S+)\s*:(\S+)\s*(.*)$")
KV = re.compile(r"(\w+):(\S+)")


def parse(path):
    events, msb, last_lsb, scenario = [], defaultdict(int), {}, "?"
    current = None
    with open(path, errors="replace") as f:
        for i, line in enumerate(f):
            line = line.rstrip("\n")
            if line.strip().startswith("TRACE_SCENARIO::"):
                scenario = line.split("::", 1)[1].strip()
            m = EV.match(line)
            if m:
                lsb, cpu = int(m.group(1), 16), int(m.group(2))
                cls, ev, rest = m.group(3), m.group(4), m.group(5)
                if cls == "CONTROL" and ev == "TIME":
                    mm = re.search(r"msb:0x([0-9a-f]+)", rest)
                    if mm:
                        msb[cpu] = int(mm.group(1), 16)
                elif lsb > 0xFFFFFFFF:          # traceprinter printed the full 64 bits
                    msb[cpu], lsb = lsb >> 32, lsb & 0xFFFFFFFF
                if cpu in last_lsb and lsb < last_lsb[cpu] and last_lsb[cpu] - lsb > 0x80000000:
                    msb[cpu] += 1                # the low 32 bits rolled over
                last_lsb[cpu] = lsb
                current = {"t": (msb[cpu] << 32) | lsb, "i": i, "cpu": cpu, "cls": cls, "ev": ev,
                           "rest": rest, "kv": dict(KV.findall(rest))}
                events.append(current)
            elif current is not None and line.startswith(" ") and ":" in line:
                k, v = line.strip().split(":", 1)
                current["kv"][k] = v.strip()
    events.sort(key=lambda e: (e["t"], e["i"]))
    return scenario, events


def refused(ev, rest):
    """A security event the kernel answered with a refusal (an ability check not allowed, or a
    path or channel request whose status is not OK)."""
    if ev == "ABLE":
        return "ALLOW" not in rest
    m = re.search(r"status:(\S+)", rest)
    return bool(m and m.group(1) != "OK") or bool(re.search(r"DENY|DENIED|REFUSE", rest))


def short(name):
    return name.rsplit("/", 1)[-1] if name else "?"


def main(path):
    scenario, events = parse(path)
    names, created = {}, set()
    for e in events:
        if e["ev"] == "PROCCREATE_NAME" and "pid" in e["kv"]:
            names[e["kv"]["pid"]] = short(e["kv"].get("name"))
        elif e["ev"] == "PROCCREATE" and "pid" in e["kv"]:
            created.add(e["kv"]["pid"])

    def who(pid):
        return names.get(pid, "pid " + pid)

    ours = {pid for pid, n in names.items() if n in PUNCTURE}
    runs = Counter()          # times a program's threads were put on a CPU
    msgs = Counter()          # (sender, receiver) -> messages
    running = {}              # cpu -> (pid, tid)
    timeline = []
    between = Counter()

    def note(text):
        timeline.append((text, dict(between)))
        between.clear()

    for e in events:
        kv, ev = e["kv"], e["ev"]
        if ev == "THRUNNING":
            running[e["cpu"]] = (kv.get("pid"), kv.get("tid"))
            if kv.get("pid") in ours:
                runs[kv["pid"]] += 1
        elif ev == "REC_PULSE":
            if kv.get("pid") in ours and who(kv["pid"]) == "guard":
                between["guard ticks"] += 1
        elif ev == "SND_MESSAGE":
            sender = running.get(e["cpu"], (None, None))[0]
            receiver = kv.get("pid")
            if sender in ours or receiver in ours:
                msgs[(who(sender) if sender else "?", who(receiver))] += 1
                if sender and who(sender) == "planner" and who(receiver) == "guard":
                    between["planner messages to the guard"] += 1
        elif e["cls"] == "USREVENT":
            mm = re.search(r'STR:"(.*?)"(?:,|$)', e["rest"])
            if mm:
                note(mm.group(1))
        elif ev == "PROCCREATE_NAME":
            n = short(kv.get("name"))
            if n in SHOWN_STARTS and kv.get("pid") in created:
                note("started %s (pid %s), by %s" % (n, kv.get("pid"), who(kv.get("ppid", "?"))))
        elif ev == "PROCDESTROY":
            if kv.get("pid") in ours or names.get(kv.get("pid")) == "slay":
                note("ended %s (pid %s)" % (who(kv["pid"]), kv["pid"]))
        elif e["cls"] == "SEC" and refused(ev, e["rest"]):
            note("security: the kernel refused %s: %s" % (who(kv.get("pid", "?")), e["rest"]))

    print("trace of scenario %s: %d events" % (scenario, len(events)))
    print("\nPuncture's programs (how many times the kernel put their threads on a CPU;")
    print("programs running before the trace began are marked *):")
    by_name = defaultdict(list)
    for pid in ours:
        by_name[names[pid]].append(pid)
    for n in PUNCTURE:
        if n in by_name:
            pids = ", ".join(p + ("" if p in created else "*") for p in sorted(by_name[n]))
            print("  %-12s pid %-28s %8d" % (n, pids, sum(runs[p] for p in by_name[n])))
    print("\nmessages involving them (sender -> receiver):")
    for (s, r), c in sorted(msgs.items(), key=lambda x: -x[1]):
        print("  %-12s -> %-12s %8d" % (s, r, c))
    print("\ntimeline, in order (counts in brackets happened since the previous line):")
    for text, counts in timeline:
        if counts:
            print("      [" + "; ".join("%s %d" % (k, v) for k, v in sorted(counts.items())) + "]")
        print("  " + text)
    if between:
        print("      [" + "; ".join("%s %d" % (k, v) for k, v in sorted(between.items())) + "] to the end of the trace")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
