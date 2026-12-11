"""Read the guard's run traces (CSV, one file per run), the rig's push recordings, and the
planner model's C code.

A trace is written by the guard on QNX (qnx/guard/guard.c): one row per force
sample from ARM until 300 samples after the stop. scripts/qnx-deploy.sh
traces-pull copies them to the Mac. A push recording is written by
bridge/rig_setup.py push on the real rig (runs/, not in the repository).

The model's inputs are computed by qnx/planner/pmodel.c, loaded here as a
shared library (make -C qnx host-lib), so training and the planner on QNX use
the same code. The planner looks at the running peak of the smoothed force
rise against depth past contact, once every 10 ms of rig time.
"""
import ctypes
import os
import re
import subprocess
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
LIB = ROOT / "qnx" / "build" / "host" / "libpmodel.so"

COLUMNS = ["rig_ms", "force", "piezo", "smoothed", "press_um", "contact", "state", "hold",
           "speed", "proposal", "note", "mark", "stop", "slope"]   # slope since 11 Dec 2026
ADVANCE, HOLD, STOPPED = 1, 2, 3
MARK_CONTACT, MARK_GIVE, MARK_TARGET = 1, 2, 64
STOP_GIVE, STOP_LIMIT, STOP_LOST, STOP_TARGET, STOP_OBSTRUCT = 1, 2, 3, 7, 9
STOP_NAMES = {0: "none", 1: "the layer gave", 2: "force ceiling", 3: "signal lost after contact", 4: "operator",
              5: "run too long", 6: "guard paused", 7: "target depth reached", 8: "rig halted it", 9: "obstruction",
              10: "no skin within reach"}
STEP_MS = 10          # the planner looks once every 10 ms
SMOOTH_N = 8          # the planner's and the guard's smoothing, samples
CONTACT_DELTA = 40.0  # the guard's contact: counts over the resting load
FORCE_FLOOR = 5.0     # pmodel.c's PM_FORCE_MIN: the output is log((F_target + 5) / (F_now + 5))


def load_run(path):
    """One trace file as a dict of numpy arrays, plus 'run', 'baseline', 'target_mm', 'lost'."""
    run, baseline, target, lost, rows, cols = None, None, 5.0, 0, [], COLUMNS[:13]
    with open(path) as f:
        for line in f:
            if line.startswith("#"):
                m = re.search(r"run (\d+), resting load ([\d.]+)", line)
                if m:
                    run, baseline = int(m.group(1)), float(m.group(2))
                m = re.search(r"target ([\d.]+) mm past contact", line)
                if m:
                    target = float(m.group(1))
                m = re.search(r"(\d+) rows lost", line)
                if m:
                    lost += int(m.group(1))
                continue
            if line.startswith("rig_ms"):
                cols = line.strip().split(",")
                continue
            rows.append([float(v) for v in line.split(",")])
    a = np.array(rows, dtype=np.float64).reshape(-1, len(cols))
    out = {c: a[:, i] for i, c in enumerate(cols)}
    out.update(run=run, baseline=baseline, target_mm=target, lost=lost, path=str(path))
    return out


def load_dir(folder):
    return [load_run(p) for p in sorted(Path(folder).glob("run-*.csv"))]


def stop_row(r):
    """Index of the first row after the guard stopped the run, or None."""
    idx = np.nonzero(r["stop"] > 0)[0]
    return int(idx[0]) if len(idx) else None


def contact_row(r):
    idx = np.nonzero((r["mark"].astype(int) & MARK_CONTACT) != 0)[0]
    return int(idx[0]) if len(idx) else None


def stop_kind(r):
    s = r["stop"][r["stop"] > 0]
    return int(s[0]) if len(s) else 0


def every_step(ms):
    """Indices of one sample every STEP_MS of rig time."""
    keep, last = [], None
    for i, t in enumerate(ms):
        if last is None or t - last >= STEP_MS:
            keep.append(i)
            last = t
    return np.array(keep, int)


def press_steps(r):
    """What the planner would have seen during the press, one step every 10 ms of rig time:
    (row indices, depth past contact mm, running peak of the force rise). From contact up to,
    not including, the stop."""
    c, e = contact_row(r), stop_row(r)
    if c is None:
        return np.array([], int), np.array([]), np.array([])
    end = e if e is not None else len(r["rig_ms"])
    env = np.maximum.accumulate(r["smoothed"][c:end] - r["baseline"])
    keep = every_step(r["rig_ms"][c:end])
    return c + keep, r["press_um"][c:end][keep] / 1000.0, env[keep]


def force_at_stop(r):
    """The running peak of the force rise at the row the guard stopped on."""
    c, e = contact_row(r), stop_row(r)
    return float(np.max(r["smoothed"][c:e + 1] - r["baseline"]))


def smooth(force, n=SMOOTH_N):
    """The mean of the last n samples, as the guard and the planner smooth."""
    c = np.cumsum(np.concatenate([[0.0], np.asarray(force, float)]))
    i = np.arange(len(force))
    lo = np.maximum(0, i - n + 1)
    return (c[i + 1] - c[lo]) / (i + 1 - lo)


def rig_push(path, target_mm=5.0):
    """A push recorded on the rig (bridge/rig_setup.py push) as the planner would have seen it:
    contact where the smoothed force first clears the resting load by 40 counts, then one step
    every 10 ms while the push goes down: (depth past contact mm, running peak of the force rise),
    and the running peak once the depth reaches target_mm. None if there was no contact."""
    import csv
    with open(path) as f:
        rows = list(csv.DictReader(f))
    phase = np.array([x["phase"] for x in rows])
    force = np.array([float(x["force"]) for x in rows])
    depth = np.array([float(x["depth_mm"]) for x in rows])
    ms = np.array([float(x["rig_ms"]) for x in rows])
    rest = phase == "rest"
    baseline = float(force[rest].mean()) if rest.any() else 0.0
    down = phase == "lower"
    force, depth, ms = force[down], depth[down], ms[down]
    s = smooth(force)
    hit = np.nonzero(s >= baseline + CONTACT_DELTA)[0]
    if not len(hit):
        return None
    c = int(hit[0])
    press = np.maximum.accumulate(depth[c:] - depth[c])
    env = np.maximum.accumulate(s[c:] - baseline)
    at = np.nonzero(press >= target_mm)[0]
    if not len(at):
        return None
    t = int(at[0])
    keep = every_step(ms[c:c + t])
    return {"baseline": baseline, "press": press[keep], "env": env[keep], "target_rise": float(env[t]),
            "contact_travel": float(depth[c])}


# ---------- the C model code ----------

_lib = None


def lib():
    global _lib
    if _lib is None:
        if not LIB.exists():
            subprocess.run(["make", "-C", str(ROOT / "qnx"), "host-lib"], check=True, capture_output=True)
        _lib = ctypes.CDLL(str(LIB))
        fp = ctypes.POINTER(ctypes.c_float)
        _lib.pm_features_sequence.argtypes = [ctypes.c_int, fp, fp, fp, fp]
        _lib.pm_load.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
        _lib.pm_predict.argtypes = [ctypes.c_void_p, fp]
        _lib.pm_predict.restype = ctypes.c_float
        _lib.pm_history_reset.argtypes = [ctypes.c_void_p]
        _lib.pm_history_add.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float]
        _lib.pm_features.argtypes = [ctypes.c_void_p, ctypes.c_float, fp]
    return _lib


def n_inputs():
    return lib().pm_inputs()


def features(press, force, left):
    """The network's inputs after each step, computed by pmodel.c; left is the distance still to
    go to the target at each step."""
    n = len(press)
    p = np.ascontiguousarray(press, dtype=np.float32)
    f = np.ascontiguousarray(force, dtype=np.float32)
    g = np.ascontiguousarray(np.broadcast_to(left, (n,)), dtype=np.float32)
    x = np.zeros((n, n_inputs()), dtype=np.float32)
    fp = ctypes.POINTER(ctypes.c_float)
    if n and lib().pm_features_sequence(n, p.ctypes.data_as(fp), f.ctypes.data_as(fp), g.ctypes.data_as(fp),
                                        x.ctypes.data_as(fp)) != 0:
        raise RuntimeError("pm_features_sequence failed")
    return x


def rise_ahead(rise_now, out):
    """pmodel.c's pm_rise_ahead: the force rise the output predicts at the target."""
    return (np.maximum(rise_now, 0.0) + FORCE_FLOOR) * np.exp(out) - FORCE_FLOOR


class History:
    """The planner's history of one run, kept by the C code, one step at a time."""

    def __init__(self):
        self.buf = ctypes.create_string_buffer(lib().pm_history_size())
        lib().pm_history_reset(self.buf)

    def add(self, press, force):
        lib().pm_history_add(self.buf, ctypes.c_float(press), ctypes.c_float(force))

    def features(self, left):
        x = np.zeros(n_inputs(), dtype=np.float32)
        if lib().pm_features(self.buf, ctypes.c_float(left), x.ctypes.data_as(ctypes.POINTER(ctypes.c_float))) != 0:
            raise RuntimeError("empty history")
        return x


class CModel:
    """A model file loaded by the planner's own C loader, for checking."""

    def __init__(self, path):
        self.buf = ctypes.create_string_buffer(lib().pm_model_size())
        err = ctypes.create_string_buffer(160)
        if lib().pm_load(self.buf, os.fsencode(path), err, 160) != 0:
            raise RuntimeError(err.value.decode())

    def predict_one(self, x):
        x = np.ascontiguousarray(x, dtype=np.float32)
        return float(lib().pm_predict(self.buf, x.ctypes.data_as(ctypes.POINTER(ctypes.c_float))))

    def predict(self, x):
        fp = ctypes.POINTER(ctypes.c_float)
        out = np.zeros(len(x), dtype=np.float32)
        for i, row in enumerate(np.ascontiguousarray(x, dtype=np.float32)):
            out[i] = lib().pm_predict(self.buf, row.ctypes.data_as(fp))
        return out
