#!/usr/bin/env python3
"""Train the AI planner's model from the guard's run traces.

    python3 ai/train_planner.py TRACE_DIR [TRACE_DIR ...] -o ai/models/planner.model --name NAME

The model predicts, at each step of a press, how much further the needle will
press before the skin gives (mm). Its inputs are the force curve against press
depth, computed by the planner's own C code (qnx/planner/pmodel.c, through
traces.py). It is a small neural network: one hidden layer of tanh units,
trained here with numpy, written as a text file the planner reads at start.

Runs that did not end in a give teach nothing about where the give is, so they
are left out. Whole runs are held out for checking (--val-frac), never single
steps, so the check is on skins the network has not seen.

Predicting too far is the costly mistake (the planner would slow down late),
so the network is trained for a cautious figure: the distance the give lies
beyond in 9 runs out of 10 (--quantile 0.1, the "pinball" loss), not its best
guess. When the force curve says little, that figure is small early, and the
planner slows down in good time.

Before writing the model it replays the planner's policy (the same speeds and
thresholds as qnx/planner/planner.c) on the held-out runs' force curves, and
reports the speed each would have reached the give at and how long it took.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import traces  # noqa: E402


def build(runs):
    """Inputs, targets and run labels from the runs that ended in a give."""
    xs, ys, ids, gives = [], [], [], []
    for k, r in enumerate(runs):
        g = traces.give_row(r)
        if g is None or traces.stop_kind(r) != traces.STOP_GIVE:
            continue
        rows, press, force = traces.press_steps(r)
        if len(rows) < 5:
            continue
        p_give = r["press_um"][g] / 1000.0
        xs.append(traces.features(press, force))
        ys.append(p_give - press)
        ids.append(np.full(len(press), k))
        gives.append(p_give)
    return np.vstack(xs), np.concatenate(ys).astype(np.float32), np.concatenate(ids), np.array(gives)


def forward(P, Z):
    H = np.tanh(Z @ P["w1"].T + P["b1"])
    return H, H @ P["w2"] + P["b2"]


def pinball(pred, y, q):
    e = y - pred
    return float(np.mean(np.maximum(q * e, (q - 1.0) * e)))


def train(Z, y, Zv, yv, hidden, epochs, lr, q, max_out, seed):
    rng = np.random.default_rng(seed)
    n_in = Z.shape[1]
    P = {"w1": rng.normal(0, 1 / np.sqrt(n_in), (hidden, n_in)), "b1": np.zeros(hidden),
         "w2": rng.normal(0, 1 / np.sqrt(hidden), hidden), "b2": np.array(float(np.mean(y)))}
    m = {k: np.zeros_like(v) for k, v in P.items()}
    v = {k: np.zeros_like(v) for k, v in P.items()}
    best, best_P, b1, b2, eps = np.inf, None, 0.9, 0.999, 1e-8
    for epoch in range(1, epochs + 1):
        H, out = forward(P, Z)
        d = np.where(y > out, -q, 1.0 - q) / len(y)      # slope of the pinball loss
        dA = np.outer(d, P["w2"]) * (1.0 - H * H)
        G = {"w1": dA.T @ Z, "b1": dA.sum(0), "w2": H.T @ d, "b2": np.array(d.sum())}
        for k in P:
            m[k] = b1 * m[k] + (1 - b1) * G[k]
            v[k] = b2 * v[k] + (1 - b2) * G[k] ** 2
            P[k] = P[k] - lr * (m[k] / (1 - b1 ** epoch)) / (np.sqrt(v[k] / (1 - b2 ** epoch)) + eps)
        if epoch % 25 == 0:
            val = pinball(np.clip(forward(P, Zv)[1], 0, max_out), yv, q)
            if val < best:
                best, best_P = val, {k: np.copy(x) for k, x in P.items()}
    return best_P


def write_model(path, name, P, mean, spread, max_out, note):
    hidden, n_in = P["w1"].shape
    f6 = lambda a: " ".join(f"{float(x):.7g}" for x in np.ravel(a))  # noqa: E731
    lines = ["# Puncture AI planner model, written by ai/train_planner.py", f"# {note}",
             "puncture-planner-model 1", f"name {name}", f"inputs {n_in}", f"hidden {hidden}",
             f"max_out {max_out:g}", f"mean {f6(mean)}", f"spread {f6(spread)}", "w1"]
    lines += [f6(row) for row in P["w1"]]
    lines += [f"b1 {f6(P['b1'])}", f"w2 {f6(P['w2'])}", f"b2 {f6(P['b2'])}", "end", ""]
    Path(path).write_text("\n".join(lines))


def policy(rem, a):
    """The planner's speed for a predicted distance (as planner.c)."""
    if rem >= a.far:
        return a.fast
    if rem <= a.near:
        return a.slow
    return a.slow + int(round((a.fast - a.slow) * (rem - a.near) / (a.far - a.near)))


def depth_rival(gives, q):
    """A rival that ignores the force curve: from the press so far alone, the
    distance the give lay beyond in (1 - q) of the training skins still intact
    at that depth."""
    gives = np.sort(np.asarray(gives))

    def predict(_x, p):
        left = gives[gives > p] - p
        return float(np.quantile(left, q)) if len(left) else 0.0
    return predict


def replay(predict, runs, a, dt=0.01):
    """Drive each held-out run's force curve with the planner's policy, step by
    step, through the C model's history: the speed at the give and the time to
    reach it. predict(inputs, press) gives the distance."""
    out = []
    for r in runs:
        c, g = traces.contact_row(r), traces.give_row(r)
        g = c + int(np.argmax(r["smoothed"][c:g + 1]))  # end at the peak: the planner never sees the fall
        press = np.maximum.accumulate(r["press_um"][c:g + 1] / 1000.0)
        force = r["smoothed"][c:g + 1] - r["baseline"]
        press, last = np.unique(press[::-1], return_index=True)
        force = force[::-1][last]                       # the newest reading at each depth
        p_give = float(press[-1])
        h, p, t, v = traces.History(), 0.0, 0.0, a.fast
        while p < p_give and t < 60.0:
            h.add(p, float(np.interp(p, press, force)))
            v = policy(predict(h.features(), p), a)
            p += v / 100.0 * a.top_mm_s * dt
            t += dt
        out.append((v, t, p_give))
    return out


def mae(pred, y, mask=None):
    if mask is not None:
        pred, y = pred[mask], y[mask]
    return float(np.mean(np.abs(pred - y))) if len(y) else float("nan")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dirs", nargs="+", help="folders of run-*.csv traces")
    ap.add_argument("-o", "--out", required=True, help="model file to write")
    ap.add_argument("--name", default="planner", help="model name (no spaces)")
    ap.add_argument("--hidden", type=int, default=16)
    ap.add_argument("--epochs", type=int, default=4000)
    ap.add_argument("--lr", type=float, default=0.01)
    ap.add_argument("--quantile", type=float, default=0.1,
                    help="train for the distance the give lies beyond in this share of runs... from below (0.1 = 9 in 10)")
    ap.add_argument("--far", type=float, default=1.2, help="mm: planner asks --fast at or beyond this (as planner -F)")
    ap.add_argument("--near", type=float, default=0.4, help="mm: planner asks --slow at or within this (as planner -n)")
    ap.add_argument("--fast", type=int, default=40)
    ap.add_argument("--slow", type=int, default=10)
    ap.add_argument("--top-mm-s", type=float, default=5.0, help="needle speed at SPEED 100")
    ap.add_argument("--max-out", type=float, default=5.0, help="mm; predictions are clipped to 0..max_out")
    ap.add_argument("--val-frac", type=float, default=0.25, help="share of runs held out for checking")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    runs = [r for d in a.dirs for r in traces.load_dir(d)]
    X, y, ids, gives = build(runs)
    y = np.clip(y, 0.0, a.max_out)
    run_ids = np.unique(ids)
    rng = np.random.default_rng(a.seed)
    val_runs = rng.choice(run_ids, size=max(1, int(round(a.val_frac * len(run_ids)))), replace=False)
    val = np.isin(ids, val_runs)

    mean = X[~val].mean(0)
    spread = np.maximum(X[~val].std(0), 1e-3)
    Z, Zv = (X[~val] - mean) / spread, (X[val] - mean) / spread
    P = train(Z.astype(np.float64), y[~val], Zv.astype(np.float64), y[val], a.hidden, a.epochs, a.lr,
              a.quantile, a.max_out, a.seed)

    pred_tr = np.clip(forward(P, Z)[1], 0, a.max_out)
    pred_v = np.clip(forward(P, Zv)[1], 0, a.max_out)
    # The plainest rival: from the press so far alone, assume the skin gives at
    # the training runs' median depth.
    typical = float(np.median(gives[~np.isin(run_ids, val_runs)]))   # gives[i] belongs to run_ids[i]
    depth_only = np.clip(typical - X[val][:, 0], 0, a.max_out)
    near = y[val] < 1.0
    late = pred_v - y[val] > 0.3

    n_params = P["w1"].size + P["b1"].size + P["w2"].size + 1
    report = [
        f"runs used: {len(run_ids)} ({len(run_ids) - len(val_runs)} to train, {len(val_runs)} held out); "
        f"steps: {int((~val).sum())} to train, {int(val.sum())} held out",
        f"network: {X.shape[1]} inputs, {a.hidden} hidden units, 1 output; {n_params} numbers",
        f"give depth in these runs: {gives.min():.2f} to {gives.max():.2f} mm of press (median {np.median(gives):.2f})",
        f"mean error, training runs: {mae(pred_tr, y[~val]):.3f} mm",
        f"mean error, held-out runs: {mae(pred_v, y[val]):.3f} mm; within 1 mm of the give: {mae(pred_v, y[val], near):.3f} mm",
        f"press depth alone (give assumed at the median, {typical:.2f} mm), held-out runs: "
        f"{mae(depth_only, y[val]):.3f} mm; within 1 mm of the give: {mae(depth_only, y[val], near):.3f} mm",
        f"held-out steps where the give came sooner than predicted: {float(np.mean(y[val] < pred_v)):.0%} "
        f"(aimed at {a.quantile:.0%})",
        f"held-out steps within 1 mm of the give where the network said 0.3 mm or more too far: "
        f"{int((late & near).sum())} of {int(near.sum())}",
    ]
    note = report[0]
    write_model(a.out, a.name, P, mean, spread, a.max_out, note)

    # The planner's own C loader and network must give the same answers.
    c = traces.CModel(a.out).predict(X[val])
    diff = float(np.max(np.abs(c - pred_v)))
    report.append(f"C planner code vs numpy on the held-out steps: largest difference {diff:.2e} mm")

    held = [r for k, r in enumerate(runs) if k in set(val_runs.tolist())]
    cm = traces.CModel(a.out)
    for label, predict in (("network", lambda x, p: cm.predict_one(x)),
                           ("press depth alone", depth_rival(gives[~np.isin(run_ids, val_runs)], a.quantile))):
        rp = replay(predict, held, a)
        sp = np.array([v for v, _, _ in rp])
        tt = np.array([t for _, t, _ in rp])
        pg = np.array([p for _, _, p in rp])
        report.append(f"replay, {label}, on the {len(rp)} held-out runs, {a.fast}% down to {a.slow}% between "
                      f"{a.far} and {a.near} mm: speed at the give {a.slow + 5}% or less in "
                      f"{int((sp <= a.slow + 5).sum())} of {len(sp)} (highest {sp.max()}%); contact to give median "
                      f"{np.median(tt):.2f} s (steady {a.slow}%: {np.median(pg / (a.slow / 100 * a.top_mm_s)):.2f} s, "
                      f"steady 30%: {np.median(pg / (0.3 * a.top_mm_s)):.2f} s)")
    print("\n".join(report))
    Path(a.out).with_suffix(".txt").write_text("\n".join(report) + "\n")
    if diff > 1e-3:
        print("the C code and the numpy network disagree", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
