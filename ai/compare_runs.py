#!/usr/bin/env python3
"""Compare planners from the guard's run traces (and, if given, the fake rig's log).

    python3 ai/compare_runs.py NAME=TRACE_DIR[,RIG_LOG] [NAME=TRACE_DIR[,RIG_LOG] ...] [--csv out.csv]

For each run: whether the guard stopped it on the give, the speed in force at
the give, the rig time from contact to the give, and, where the planner sent
its prediction as a note, how far off the prediction was. From the fake rig's
log: how far the needle travelled past the give.
"""
import argparse
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import traces  # noqa: E402


def rig_travel(log):
    """Travel past the give per rig run, in run order, from the fake rig's summary."""
    out = []
    for line in Path(log).read_text().splitlines():
        m = re.match(r"run (\d+): skin gave at [\d.]+ mm \(peak \d+\); halted ([\d.]+) mm past the give", line)
        if m:
            out.append((int(m.group(1)), float(m.group(2))))
        elif re.match(r"run \d+: no give", line):
            out.append((int(line.split()[1].rstrip(":")), None))
    return [t for _, t in sorted(out)]


def per_run(r):
    c, g = traces.contact_row(r), traces.give_row(r)
    row = {"run": r["run"], "stop": traces.stop_kind(r), "gave": g is not None and traces.stop_kind(r) == 1}
    if c is not None and g is not None:
        row["speed_at_give"] = int(r["speed"][g])
        row["contact_to_give_s"] = (r["rig_ms"][g] - r["rig_ms"][c]) / 1000.0
        row["press_at_give_mm"] = r["press_um"][g] / 1000.0
        rows, press, _ = traces.press_steps(r)
        notes = r["note"][rows]
        have = notes >= 0
        if have.any():
            actual = row["press_at_give_mm"] - press[have]
            pred = notes[have] / 1000.0
            row["ai_error_mm"] = float(np.mean(np.abs(pred - actual)))
            nearby = actual < 1.0
            row["ai_error_near_mm"] = float(np.mean(np.abs(pred[nearby] - actual[nearby]))) if nearby.any() else None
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
        travel = rig_travel(log) if log else []
        for i, row in enumerate(rows):
            row["arm"] = name
            row["travel_past_give_mm"] = travel[i] if i < len(travel) else None
        all_rows += rows
        gave = [r for r in rows if r["gave"]]
        col = lambda k: np.array([r[k] for r in gave if r.get(k) is not None], float)  # noqa: E731
        sp, tt, tr, er, en = (col("speed_at_give"), col("contact_to_give_s"), col("travel_past_give_mm"),
                              col("ai_error_mm"), col("ai_error_near_mm"))
        fmt = lambda v, f: (f % v) if len(np.atleast_1d(v)) and np.all(np.isfinite(v)) else "-"  # noqa: E731
        table.append([name, str(len(rows)), str(len(gave)),
                      f"{fmt(np.median(sp) if len(sp) else np.nan, '%.0f')}% (highest {fmt(sp.max() if len(sp) else np.nan, '%.0f')}%)",
                      f"{fmt(np.median(tt) if len(tt) else np.nan, '%.2f')} s",
                      f"{fmt(np.median(tr) if len(tr) else np.nan, '%.3f')} mm (most {fmt(tr.max() if len(tr) else np.nan, '%.3f')})",
                      f"{fmt(er.mean() if len(er) else np.nan, '%.2f')} mm / {fmt(en.mean() if len(en) else np.nan, '%.2f')} mm"])
    head = ["planner", "runs", "stopped on the give", "speed at the give, median", "contact to give, median",
            "travel past the give, median", "AI error: whole press / last 1 mm"]
    widths = [max(len(h), *(len(t[i]) for t in table)) for i, h in enumerate(head)]
    print(" | ".join(h.ljust(w) for h, w in zip(head, widths)))
    print("-+-".join("-" * w for w in widths))
    for t in table:
        print(" | ".join(v.ljust(w) for v, w in zip(t, widths)))
    if a.csv:
        keys = ["arm", "run", "stop", "gave", "speed_at_give", "contact_to_give_s", "press_at_give_mm",
                "travel_past_give_mm", "ai_error_mm", "ai_error_near_mm"]
        with open(a.csv, "w") as f:
            f.write(",".join(keys) + "\n")
            for r in all_rows:
                f.write(",".join("" if r.get(k) is None else str(r[k]) for k in keys) + "\n")


if __name__ == "__main__":
    main()
