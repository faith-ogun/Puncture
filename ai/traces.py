"""Read the guard's run traces (CSV, one file per run) and the planner model's C code.

A trace is written by the guard on QNX (qnx/guard/guard.c): one row per force
sample from ARM until 300 samples after the stop. scripts/qnx-deploy.sh
traces-pull copies them to the Mac.

The model's inputs are computed by qnx/planner/pmodel.c, loaded here as a
shared library (make -C qnx host-lib), so training and the planner on QNX use
the same code.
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
           "speed", "proposal", "note", "mark", "stop"]
ADVANCE, HOLD, STOPPED = 1, 2, 3
MARK_CONTACT, MARK_GIVE = 1, 2
STOP_GIVE = 1
STEP_MS = 10          # the planner looks once every 10 ms


def load_run(path):
    """One trace file as a dict of numpy arrays, plus 'run', 'baseline', 'lost'."""
    run, baseline, lost, rows = None, None, 0, []
    with open(path) as f:
        for line in f:
            if line.startswith("#"):
                m = re.search(r"run (\d+), resting load ([\d.]+)", line)
                if m:
                    run, baseline = int(m.group(1)), float(m.group(2))
                m = re.search(r"(\d+) rows lost", line)
                if m:
                    lost += int(m.group(1))
                continue
            if line.startswith("rig_ms"):
                continue
            rows.append([float(v) for v in line.split(",")])
    a = np.array(rows, dtype=np.float64).reshape(-1, len(COLUMNS))
    out = {c: a[:, i] for i, c in enumerate(COLUMNS)}
    out.update(run=run, baseline=baseline, lost=lost, path=str(path))
    return out


def load_dir(folder):
    return [load_run(p) for p in sorted(Path(folder).glob("run-*.csv"))]


def give_row(r):
    """Index of the row where the guard's detector confirmed the give, or None."""
    idx = np.nonzero((r["mark"].astype(int) & MARK_GIVE) != 0)[0]
    return int(idx[0]) if len(idx) else None


def contact_row(r):
    idx = np.nonzero((r["mark"].astype(int) & MARK_CONTACT) != 0)[0]
    return int(idx[0]) if len(idx) else None


def stop_kind(r):
    s = r["stop"][r["stop"] > 0]
    return int(s[0]) if len(s) else 0


def press_steps(r):
    """What the planner would have seen during the press, one step every 10 ms
    of rig time: (row indices, press mm, force rise). Up to, not including, the give."""
    c, g = contact_row(r), give_row(r)
    if c is None:
        return np.array([], int), np.array([]), np.array([])
    end = g if g is not None else len(r["rig_ms"])
    t = r["rig_ms"][c:end]
    keep, last = [], None
    for i, ms in enumerate(t):
        if last is None or ms - last >= STEP_MS:
            keep.append(c + i)
            last = ms
    keep = np.array(keep, int)
    press = r["press_um"][keep] / 1000.0
    force = r["smoothed"][keep] - r["baseline"]
    return keep, press, force


# ---------- the C model code ----------

_lib = None


def lib():
    global _lib
    if _lib is None:
        if not LIB.exists():
            subprocess.run(["make", "-C", str(ROOT / "qnx"), "host-lib"], check=True, capture_output=True)
        _lib = ctypes.CDLL(str(LIB))
        fp = ctypes.POINTER(ctypes.c_float)
        _lib.pm_features_sequence.argtypes = [ctypes.c_int, fp, fp, fp]
        _lib.pm_load.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
        _lib.pm_predict.argtypes = [ctypes.c_void_p, fp]
        _lib.pm_predict.restype = ctypes.c_float
        _lib.pm_history_reset.argtypes = [ctypes.c_void_p]
        _lib.pm_history_add.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float]
        _lib.pm_features.argtypes = [ctypes.c_void_p, fp]
    return _lib


def n_inputs():
    return lib().pm_inputs()


def features(press, force):
    """The network's inputs after each step, computed by pmodel.c."""
    n = len(press)
    p = np.ascontiguousarray(press, dtype=np.float32)
    f = np.ascontiguousarray(force, dtype=np.float32)
    x = np.zeros((n, n_inputs()), dtype=np.float32)
    fp = ctypes.POINTER(ctypes.c_float)
    if n and lib().pm_features_sequence(n, p.ctypes.data_as(fp), f.ctypes.data_as(fp), x.ctypes.data_as(fp)) != 0:
        raise RuntimeError("pm_features_sequence failed")
    return x


class History:
    """The planner's history of one run, kept by the C code, one step at a time."""

    def __init__(self):
        self.buf = ctypes.create_string_buffer(lib().pm_history_size())
        lib().pm_history_reset(self.buf)

    def add(self, press, force):
        lib().pm_history_add(self.buf, ctypes.c_float(press), ctypes.c_float(force))

    def features(self):
        x = np.zeros(n_inputs(), dtype=np.float32)
        if lib().pm_features(self.buf, x.ctypes.data_as(ctypes.POINTER(ctypes.c_float))) != 0:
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
