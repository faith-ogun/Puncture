#!/usr/bin/env python3
"""Train the AI planner's model from the guard's run traces.

    python3 ai/train_planner.py TRACE_DIR [TRACE_DIR ...] -o ai/models/planner.model --name NAME
                                [--rig PUSH.csv ...]

The guard stops the needle at a target depth past contact (qnx/guard/rules.h). The model
predicts, at each step of a press, the force the needle will need at that target: the skin
grips the needle and is dragged down with it, so the force climbs for as long as the needle
moves, and how steeply depends on the skin. Its inputs are the force curve against depth past
contact (the running peak of the smoothed force, so a dip never lowers it) and the distance
still to go, computed by the planner's own C code (qnx/planner/pmodel.c, through traces.py).
Its output is log((F_target + 5) / (F_now + 5)). It is a small neural network: one hidden
layer of tanh units, trained here with numpy, written as a text file the planner reads at start.

Only runs the guard stopped at the target depth teach where the force ends up; the others are
left out. Every step of a run is used with the run's own target, and also with a few nearer
targets read off the same run (the force at any depth it passed is known), so the network
learns to use the distance still to go and is not tied to one target depth. Whole runs are
held out for checking (--val-frac), never single steps, so the check is on skins the network
has not seen; the held-out figures use the guard's own target only.

Predicting too low is the costly mistake (the planner would not slow down for a skin that will
need nearly the ceiling), so the network is trained for a cautious figure: the force at the
target comes out below the prediction in 9 runs out of 10 (--quantile 0.9, the "pinball" loss),
not its best guess.

It reports the error in counts against a plain rival that ignores the curve's shape (depth
alone: the same cautious share of the training runs' force ratios at the same depth past
contact), replays the planner's policy (the same speeds and thresholds as
qnx/planner/planner.c) on the held-out runs, and with --rig checks the predictions on pushes
recorded on the real rig (bridge/rig_setup.py push).
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import traces  # noqa: E402

FLOOR = traces.FORCE_FLOOR


def build(runs, rng, extra):
    """Inputs, targets and labels from the runs the guard stopped at the target depth.
    Returns X, y, run ids, a mask of rows at the run's own target, and per row (rise now,
    rise at the target, distance to go, depth past contact)."""
    xs, ys, ids, own, now, at, left, dep = [], [], [], [], [], [], [], []
    for k, r in enumerate(runs):
        if traces.stop_kind(r) != traces.STOP_TARGET or traces.contact_row(r) is None:
            continue
        rows, press, env = traces.press_steps(r)
        if len(rows) < 5:
            continue
        p_end = max(float(press[-1]), r["press_um"][traces.stop_row(r)] / 1000.0)
        f_end = traces.force_at_stop(r)
        base = traces.features(press, env, p_end - press)
        targets = [(np.full(len(press), p_end), np.full(len(press), f_end), True)]
        for _ in range(extra):   # nearer targets the run passed: the force there is known
            t = press + rng.uniform(0.0, 1.0, len(press)) * (p_end - press)
            targets.append((t, np.interp(t, press, env, right=f_end), False))
        for t, f_t, is_own in targets:
            x = base.copy()
            x[:, 9] = np.maximum(t - press, 0.0)
            xs.append(x)
            ys.append(np.log((f_t + FLOOR) / (np.maximum(env, 0.0) + FLOOR)))
            ids.append(np.full(len(press), k))
            own.append(np.full(len(press), is_own))
            now.append(env)
            at.append(f_t)
            left.append(t - press)
            dep.append(press)
    cat = np.concatenate
    return (np.vstack(xs), cat(ys).astype(np.float32), cat(ids), cat(own), cat(now), cat(at), cat(left), cat(dep))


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
    lines = ["# Puncture AI planner model, written by ai/train_planner.py",
             "# predicts log((F_target + 5) / (F_now + 5)): the force at the guard's target depth", f"# {note}",
             "puncture-planner-model 2", f"name {name}", f"inputs {n_in}", f"hidden {hidden}",
             f"max_out {max_out:g}", f"mean {f6(mean)}", f"spread {f6(spread)}", "w1"]
    lines += [f6(row) for row in P["w1"]]
    lines += [f"b1 {f6(P['b1'])}", f"w2 {f6(P['w2'])}", f"b2 {f6(P['b2'])}", "end", ""]
    Path(path).write_text("\n".join(lines))


def ramp(x, slow_at, fast_at, a):
    """planner.c's ramp: --fast at or beyond fast_at, --slow at or within slow_at, a line between."""
    if (x >= fast_at) if fast_at > slow_at else (x <= fast_at):
        return a.fast
    if (x <= slow_at) if fast_at > slow_at else (x >= slow_at):
        return a.slow
    return a.slow + int(round((a.fast - a.slow) * (x - slow_at) / (fast_at - slow_at)))


def policy(left, share, a):
    """planner.c's policy: the lower of the speed for the distance to go and the speed for the
    predicted force at the target as a share of the ceiling."""
    return min(ramp(left, a.near, a.far, a), ramp(share, a.high, a.warn, a))


class DepthRival:
    """The plain rival: from the depth past contact alone, the training runs' force ratio to
    their own target (the same quantile as the network), in 0.25 mm bins."""

    def __init__(self, press, y, q, target):
        self.edges = np.arange(0.0, target + 0.25, 0.25)
        b = np.clip(np.digitize(press, self.edges) - 1, 0, len(self.edges) - 1)
        self.ratio = np.array([np.quantile(y[b == i], q) if (b == i).any() else 0.0 for i in range(len(self.edges))])

    def predict(self, press, env):
        b = np.clip(np.digitize(press, self.edges) - 1, 0, len(self.edges) - 1)
        return traces.rise_ahead(env, self.ratio[b])


def replay(cm, runs, a, dt=0.01):
    """Drive each held-out run's force curve with the planner's policy, step by step, through
    the C model's history: the speed at the target, the time from contact to the target, and
    the lowest speed asked on the way."""
    out = []
    for r in runs:
        _, press, env = traces.press_steps(r)
        press, last = np.unique(press[::-1], return_index=True)
        env = env[::-1][last]                        # the newest reading at each depth
        target = r["target_mm"]
        h, p, t, v, low = traces.History(), 0.0, 0.0, a.fast, 100
        while p < target and t < 60.0:
            f = float(np.interp(p, press, env))
            h.add(p, f)
            pred = r["baseline"] + traces.rise_ahead(f, cm.predict_one(h.features(target - p)))
            v = policy(target - p, pred / a.ceiling, a)
            if target - p >= a.far:
                low = min(low, v)   # before the depth ramp: any slowing is the force prediction's
            p += v / 100.0 * a.top_mm_s * dt
            t += dt
        out.append((v, t, low))
    return out


def rig_check(cm, paths, a, rival):
    """The model's predictions on pushes recorded on the rig."""
    lines = []
    for path in paths:
        push = traces.rig_push(path, a.rig_target)
        name = Path(path).name
        if push is None:
            lines.append(f"rig push {name}: no contact, or it never reached {a.rig_target:g} mm past contact")
            continue
        press, env, f_t = push["press"], push["env"], push["target_rise"]
        x = traces.features(press, env, a.rig_target - press)
        pred = traces.rise_ahead(env, cm.predict(x))
        line = rival.predict(press, env)
        err = pred - f_t
        bins = [("whole press", press >= 0), ("first 2 mm", press < 2.0), ("2 to 4 mm", (press >= 2.0) & (press < 4.0)),
                ("last 1 mm", press >= a.rig_target - 1.0)]
        parts = []
        for label, m in bins:
            if m.any():
                parts.append(f"{label} {np.mean(np.abs(err[m])):.0f}")
        lines.append(
            f"rig push {name}: force at {a.rig_target:g} mm past contact {f_t + push['baseline']:.0f}; "
            f"network's mean error (counts): {', '.join(parts)}; at contact it predicted {pred[0] + push['baseline']:.0f}; "
            f"actual at or below the prediction in {np.mean(f_t <= pred):.0%} of steps (aimed at {a.quantile:.0%}); "
            f"depth alone (the rival) {np.mean(np.abs(line - f_t)):.0f} over the whole press, "
            f"{np.mean(np.abs(line - f_t)[press >= a.rig_target - 1.0]):.0f} in the last 1 mm")
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dirs", nargs="+", help="folders of run-*.csv traces")
    ap.add_argument("-o", "--out", required=True, help="model file to write")
    ap.add_argument("--name", default="planner", help="model name (no spaces)")
    ap.add_argument("--hidden", type=int, default=16)
    ap.add_argument("--epochs", type=int, default=4000)
    ap.add_argument("--lr", type=float, default=0.01)
    ap.add_argument("--quantile", type=float, default=0.9,
                    help="train for the force the target's force stays at or under in this share of runs")
    ap.add_argument("--extra", type=int, default=3, help="nearer targets read off each step (0: the run's own only)")
    ap.add_argument("--far", type=float, default=1.2, help="mm to go: planner asks --fast at or beyond (planner -F)")
    ap.add_argument("--near", type=float, default=0.4, help="mm to go: planner asks --slow at or within (planner -n)")
    ap.add_argument("--warn", type=float, default=0.7, help="predicted force share of the ceiling for --fast (planner -w)")
    ap.add_argument("--high", type=float, default=0.9, help="...and for --slow (planner -h)")
    ap.add_argument("--fast", type=int, default=40)
    ap.add_argument("--slow", type=int, default=10)
    ap.add_argument("--ceiling", type=float, default=600.0, help="the guard's force ceiling, counts (guard -L)")
    ap.add_argument("--top-mm-s", type=float, default=5.0, help="needle speed at SPEED 100")
    ap.add_argument("--max-out", type=float, default=3.0, help="outputs are clipped to 0..max_out")
    ap.add_argument("--val-frac", type=float, default=0.25, help="share of runs held out for checking")
    ap.add_argument("--rig", nargs="*", default=[], help="push recordings from the rig to check the model on")
    ap.add_argument("--rig-target", type=float, default=5.0, help="target depth past contact for --rig, mm")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    runs = [r for d in a.dirs for r in traces.load_dir(d)]
    rng = np.random.default_rng(a.seed)
    X, y, ids, own, now, at, left, dep = build(runs, rng, a.extra)
    y = np.clip(y, 0.0, a.max_out)
    run_ids = np.unique(ids)
    val_runs = rng.choice(run_ids, size=max(1, int(round(a.val_frac * len(run_ids)))), replace=False)
    val = np.isin(ids, val_runs)

    mean = X[~val].mean(0)
    spread = np.maximum(X[~val].std(0), 1e-3)
    Z, Zv = (X[~val] - mean) / spread, (X[val] - mean) / spread
    P = train(Z.astype(np.float64), y[~val], Zv.astype(np.float64), y[val], a.hidden, a.epochs, a.lr,
              a.quantile, a.max_out, a.seed)

    out_v = np.clip(forward(P, Zv)[1], 0, a.max_out)
    out_t = np.clip(forward(P, Z)[1], 0, a.max_out)
    # Figures in counts, on the held-out runs at their own target.
    vo = own[val]
    pred_v = traces.rise_ahead(now[val], out_v)[vo]
    act_v = at[val][vo]
    left_v = left[val][vo]
    pred_t = traces.rise_ahead(now[~val], out_t)[own[~val]]
    act_t = at[~val][own[~val]]
    n_held = len(val_runs)
    held = [r for k, r in enumerate(runs) if k in set(val_runs.tolist())]
    tr_own = own & ~val
    rival_model = DepthRival(dep[tr_own], y[tr_own], a.quantile, float(np.max(left[own])))
    rival = rival_model.predict(dep[val][vo], now[val][vo])
    targets = np.array([r["target_mm"] for r in runs if traces.stop_kind(r) == traces.STOP_TARGET])
    f_ends = np.array([traces.force_at_stop(r) for r in runs if traces.stop_kind(r) == traces.STOP_TARGET])

    def mae(p, q, m=None):
        if m is not None:
            p, q = p[m], q[m]
        return float(np.mean(np.abs(p - q))) if len(q) else float("nan")

    n_params = P["w1"].size + P["b1"].size + P["w2"].size + 1
    report = [
        f"runs used: {len(run_ids)} ({len(run_ids) - n_held} to train, {n_held} held out); "
        f"steps: {int((~val).sum())} to train (with {a.extra} nearer targets each), {int(vo.sum())} held out",
        f"network: {X.shape[1]} inputs, {a.hidden} hidden units, 1 output; {n_params} numbers",
        f"target depth in these runs: {targets.min():.2f} to {targets.max():.2f} mm past contact; force rise there "
        f"{f_ends.min():.0f} to {f_ends.max():.0f} counts (median {np.median(f_ends):.0f})",
        f"mean error at the target, training runs: {mae(pred_t, act_t):.1f} counts",
        f"mean error at the target, held-out runs: {mae(pred_v, act_v):.1f} counts; with 3 mm or more to go "
        f"{mae(pred_v, act_v, left_v >= 3.0):.1f}; 1 to 3 mm {mae(pred_v, act_v, (left_v >= 1.0) & (left_v < 3.0)):.1f}; "
        f"under 1 mm {mae(pred_v, act_v, left_v < 1.0):.1f}",
        f"depth alone (the rival), held-out runs: {mae(rival, act_v):.1f} counts; with 3 mm or more to go "
        f"{mae(rival, act_v, left_v >= 3.0):.1f}; 1 to 3 mm {mae(rival, act_v, (left_v >= 1.0) & (left_v < 3.0)):.1f}; "
        f"under 1 mm {mae(rival, act_v, left_v < 1.0):.1f}; at or below it {float(np.mean(act_v <= rival)):.0%}",
        f"held-out steps where the force at the target came out at or below the prediction: "
        f"{float(np.mean(act_v <= pred_v)):.0%} (aimed at {a.quantile:.0%})",
    ]
    note = report[0]
    write_model(a.out, a.name, P, mean, spread, a.max_out, note)

    # The planner's own C loader and network must give the same answers.
    cm = traces.CModel(a.out)
    c = cm.predict(X[val])
    diff = float(np.max(np.abs(c - out_v)))
    report.append(f"C planner code vs numpy on the held-out steps: largest difference {diff:.2e} (log ratio)")

    rp = replay(cm, held, a)
    if rp:
        sp = np.array([v for v, _, _ in rp])
        tt = np.array([t for _, t, _ in rp])
        lo = np.array([w for _, _, w in rp])
        report.append(f"replay of the planner on the {len(rp)} held-out runs ({a.fast}% to {a.slow}%, by depth over the "
                      f"last {a.far} mm, by force between {a.warn:.0%} and {a.high:.0%} of a {a.ceiling:.0f} ceiling): "
                      f"speed at the target {a.slow}% in {int((sp <= a.slow).sum())} of {len(sp)}; slowed by the force "
                      f"prediction (under {a.fast}% before the last {a.far} mm) in {int((lo < a.fast).sum())}; contact "
                      f"to target median {np.median(tt):.2f} s (steady {a.slow}%: "
                      f"{np.median(targets) / (a.slow / 100 * a.top_mm_s):.2f} s)")
    report += rig_check(cm, a.rig, a, rival_model)
    print("\n".join(report))
    Path(a.out).with_suffix(".txt").write_text("\n".join(report) + "\n")
    if diff > 1e-3:
        print("the C code and the numpy network disagree", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
