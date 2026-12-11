#!/usr/bin/env python3
"""Compare planners from the guard's run traces (and, if given, the fake rig's log).

    python3 ai/compare_runs.py NAME=TRACE_DIR[,RIG_LOG] [NAME=TRACE_DIR[,RIG_LOG] ...] [--csv out.csv]

For each run: what stopped it, the speed in force at the target depth, the rig time from
contact to the target, and, where the planner sent its prediction as a note, how far off the
predicted force at the target was. From the fake rig's log: how far past the target the tip
really was when it halted (the tip's own depth past first touch, against the target).
"""
import argparse
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import traces  # noqa: E402


def rig_past_target(log):
    """The tip's depth past the target when it halted, per rig run with contact, in run order,
    from the fake rig's summary."""
    out = []
    for line in Path(log).read_text().splitlines():
        m = re.match(r"run (\d+): contact at [\d.]+ mm; halted [\d.]+ mm past it \(([+-][\d.]+) mm from", line)
        if m:
            out.append((int(m.group(1)), float(m.group(2))))
        elif re.match(r"run \d+: no contact", line):
            out.append((int(line.split()[1].rstrip(":")), None))
    return [t for _, t in sorted(out)]


def per_run(r):
    c, e = traces.contact_row(r), traces.stop_row(r)
    stop = traces.stop_kind(r)
    row = {"run": r["run"], "stop": traces.STOP_NAMES.get(stop, str(stop)), "target": stop == traces.STOP_TARGET}
    if c is not None and e is not None:
        row["depth_at_stop_mm"] = r["press_um"][e] / 1000.0
        row["force_at_stop"] = traces.force_at_stop(r) + r["baseline"]
        row["speed_at_stop"] = int(r["speed"][e - 1]) if e > 0 else 0
        row["contact_to_stop_s"] = (r["rig_ms"][e] - r["rig_ms"][c]) / 1000.0
        rows, press, _ = traces.press_steps(r)
        notes = r["note"][rows]
        have = notes >= 0
        if have.any() and row["target"]:
            actual = row["force_at_stop"]
            err = np.abs(notes[have] - actual)
            row["ai_error"] = float(np.mean(err))
            nearby = (r["target_mm"] - press[have]) < 1.0
            row["ai_error_near"] = float(np.mean(err[nearby])) if nearby.any() else None
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("arms", nargs="+")
    ap.add_argument("--csv")
    a = ap.parse_args()
    table, all_rows = [], []
    for spec in a.arms:
        name, _, rest = spec.partition("=")
        folder, _, log = rest.partition(",")
        rows = [per_run(r) for r in traces.load_dir(folder)]
        past = [t for t in rig_past_target(log) if t is not None] if log else []
        touched = [row for row in rows if "depth_at_stop_mm" in row]
        for i, row in enumerate(touched):
            row["rig_past_target_mm"] = past[i] if i < len(past) else None
        for row in rows:
            row["arm"] = name
        all_rows += rows
        hit = [r for r in rows if r["target"]]
        col = lambda k: np.array([r[k] for r in hit if r.get(k) is not None], float)  # noqa: E731
        sp, tt, pt, er, en = (col("speed_at_stop"), col("contact_to_stop_s"), col("rig_past_target_mm"),
                              col("ai_error"), col("ai_error_near"))
        med = lambda v, f: (f % np.median(v)) if len(v) else "-"  # noqa: E731
        mx = lambda v, f: (f % np.max(v)) if len(v) else "-"  # noqa: E731
        mn = lambda v, f: (f % np.mean(v)) if len(v) else "-"  # noqa: E731
        table.append([name, str(len(rows)), str(len(hit)), f"{med(sp, '%.0f')}% (highest {mx(sp, '%.0f')}%)",
                      f"{med(tt, '%.2f')} s", f"{med(pt, '%+.3f')} mm (most {mx(pt, '%+.3f')})",
                      f"{mn(er, '%.0f')} / {mn(en, '%.0f')}"])
    head = ["planner", "runs", "stopped at the target", "speed at the target, median", "contact to target, median",
            "tip past the target, median", "AI error, counts: whole press / last 1 mm"]
    widths = [max(len(h), *(len(t[i]) for t in table)) for i, h in enumerate(head)]
    print(" | ".join(h.ljust(w) for h, w in zip(head, widths)))
    print("-+-".join("-" * w for w in widths))
    for t in table:
        print(" | ".join(v.ljust(w) for v, w in zip(t, widths)))
    if a.csv:
        keys = ["arm", "run", "stop", "target", "depth_at_stop_mm", "force_at_stop", "speed_at_stop",
                "contact_to_stop_s", "rig_past_target_mm", "ai_error", "ai_error_near"]
        with open(a.csv, "w") as f:
            f.write(",".join(keys) + "\n")
            for r in all_rows:
                f.write(",".join("" if r.get(k) is None else str(r[k]) for k in keys) + "\n")


if __name__ == "__main__":
    main()
