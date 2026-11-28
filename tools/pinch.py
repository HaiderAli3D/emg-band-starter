#!/usr/bin/env python3
"""Pinch recognition: which finger touches the thumb, shown as percentages.

Runs on the laptop with the clench program on the board. It uses every emg
column the board sends: emg1 and emg2 (flexors, D0 and D1) and emg3 (extensor,
D3, back of the forearm).

    python tools/pinch.py                 # loads pinch_model.json if it is there
    python tools/pinch.py --rounds 4      # longer calibration, usually more accurate
    python tools/pinch.py --analyze       # no board: re-run the method search on
                                          # the last calibration (pinch_data.json)

A second window shows the live line graphs, the same as plot.py.

Press g in the window to calibrate (about 80 s): relax, then pinch thumb to
index, middle and ring finger, make a fist and spread the hand wide, 3 s each,
three times through. The fist and the spread are gestures of their own, and they
also set each sensor's 100% mark (fist for the flexors, spread for the extensor),
so every pinch is measured against your real maximum. Made a mistake?
Press g again to start over, or Esc to cancel and keep the previous calibration.
Calibration always produces a model, even a poor one; the quality score says how
far to trust it.

How it finds the best method. There is no single right way to read three
envelope signals, so after each calibration it tries several and keeps the one
that does best on data it did not learn from (it learns from some rounds and is
tested on the round it skipped). The candidates combine:

  features   volts       the raw sensor voltages
             activation  each sensor scaled from its own rest (0) to a strong pinch (1)
             log         log of activation: a harder or softer pinch moves all
                         sensors by the same amount, so the finger pattern stays put
             pattern     total effort plus each sensor's share of it
  classifier LDA         one shared spread for every gesture (robust with little data)
             QDA         each gesture has its own spread (can lean towards the
                         gesture with the widest spread when signals are weak)
             kNN         votes of the 25 most similar calibration moments

Each sensor's value is reported too: the quality without it, so you can see
whether moving an electrode helps.

Needs:  pip install pyserial matplotlib   (numpy comes with matplotlib)
"""
import argparse
import json
import sys
import time

import numpy as np

from plot import COMMAND_KEYS, Reader, build_figure, find_port, unbind_keys   # same folder

PINCHES = ["index", "middle", "ring"]   # thumb to this finger
GESTURES = PINCHES + ["fist", "spread"]
CLASSES = ["rest"] + GESTURES
HOLD_S = 3.0           # each pinch is held this long
RELAX_S = 2.0          # relax between pinches (these samples teach "rest")
FIRST_RELAX_S = 3.0
SKIP_S = 0.7           # ignore the start of each hold or relax: the hand is still moving
SMOOTH = 20            # lines averaged into one reading (0.2 s), in calibration and live
DEFAULT_ROUNDS = 3
SHRINK = 0.3           # QDA: blend each gesture's spread with the shared spread
FLOOR = 0.02           # no spread is assumed tighter than 2% of the feature's overall
                       # spread, so a dead or very steady sensor never breaks the maths
KNN_K = 25
TEMPS = [0.5, 1, 1.5, 2, 3, 5, 8, 12, 20, 35, 60, 100, 200]   # candidate "softness" values
MIX = 0.02             # blend in 2% uniform, so nothing ever shows exactly 0% or 100%
MISSING = -1e9         # score for a gesture with no calibration data
MODEL_FILE = "pinch_model.json"
DATA_FILE = "pinch_data.json"


# ---- Features --------------------------------------------------------------------

def norm_params(chunks):
    """Each sensor's rest level (0) and its 100% mark, from calibration chunks.
    The 100% mark is the strongest of fist and spread on that sensor (the fist
    for the flexors, the spread for the extensor), or the 95th percentile of
    everything if neither was recorded."""
    allx = np.vstack([x for _, _, x in chunks])
    rest = [x for c, _, x in chunks if c == "rest"]
    base = np.median(np.vstack(rest), 0) if rest else np.percentile(allx, 10, 0)
    full = [x for c, _, x in chunks if c in ("fist", "spread")]
    top = np.percentile(np.vstack(full), 90, 0) if full else np.percentile(allx, 95, 0)
    scale = np.maximum(top - base, 0.05)
    return {"base": base.tolist(), "scale": scale.tolist()}


def features(name, v, norm):
    """v: raw volts, array (n, sensors). Returns array (n, features)."""
    if name == "volts":
        return v
    act = np.clip((v - np.array(norm["base"])) / np.array(norm["scale"]), 0, None)
    if name == "activation":
        return act
    if name == "log":
        return np.log(act + 0.05)
    total = act.sum(1, keepdims=True)                  # "pattern"
    return np.hstack([total, act / (total + 0.1)])


def smooth(x):
    """Moving average of SMOOTH lines, the same as the live reading."""
    if len(x) <= SMOOTH:
        return x.mean(0, keepdims=True) if len(x) else x
    c = np.cumsum(np.vstack([np.zeros((1, x.shape[1])), x]), 0)
    return (c[SMOOTH:] - c[:-SMOOTH]) / SMOOTH


# ---- Classifiers: each returns one log score per class in CLASSES ----------------

def fit(kind, X, y):
    present = [c for c in CLASSES if (y == c).any()]
    if kind == "kNN":
        mu, sd = X.mean(0), X.std(0) + 1e-6
        step = max(1, len(X) // 3000)                  # keep at most about 3000 points
        return {"kind": kind, "mu": mu.tolist(), "sd": sd.tolist(),
                "X": ((X[::step] - mu) / sd).round(4).tolist(), "y": y[::step].tolist()}
    d = X.shape[1]
    floor = np.diag(FLOOR * X.var(0) + 1e-6)
    covs = {c: np.cov(X[y == c].T).reshape(d, d) if (y == c).sum() > 2 else np.zeros((d, d))
            for c in present}
    counts = {c: (y == c).sum() for c in present}
    pooled = sum(covs[c] * counts[c] for c in present) / sum(counts.values())
    model = {"kind": kind, "classes": present, "means": [], "covs": []}
    for c in present:
        cov = pooled if kind == "LDA" else (1 - SHRINK) * covs[c] + SHRINK * pooled
        model["means"].append(X[y == c].mean(0).tolist())
        model["covs"].append((cov + floor).tolist())
    return model


def scores(model, X):
    """Array (n, len(CLASSES)) of log scores; higher means more likely."""
    out = np.full((len(X), len(CLASSES)), MISSING)
    if model["kind"] == "kNN":
        Z = (X - np.array(model["mu"])) / np.array(model["sd"])
        P, labels = np.array(model["X"]), np.array(model["y"])
        k = min(KNN_K, len(P))
        for start in range(0, len(Z), 500):            # in blocks, to keep memory small
            z = Z[start:start + 500]
            d2 = ((z[:, None, :] - P[None, :, :]) ** 2).sum(-1)
            near = labels[np.argpartition(d2, k - 1, axis=1)[:, :k]]
            for j, c in enumerate(CLASSES):
                out[start:start + 500, j] = np.log(((near == c).sum(1) + 0.5) / (k + 0.5 * len(CLASSES)))
        return out
    for c, m, s in zip(model["classes"], model["means"], model["covs"]):
        s = np.asarray(s)
        diff = X - np.asarray(m)
        maha = np.einsum("ij,jk,ik->i", diff, np.linalg.inv(s), diff)
        out[:, CLASSES.index(c)] = -0.5 * (maha + np.linalg.slogdet(s)[1])
    return out


def softmax(S, temp):
    z = S / temp
    p = np.exp(z - z.max(1, keepdims=True))
    p /= p.sum(1, keepdims=True)
    return (1 - MIX) * p + MIX / len(CLASSES)


# ---- Choosing the method -----------------------------------------------------------

METHODS = [(f, k) for f in ("volts", "activation", "log", "pattern") for k in ("LDA", "QDA")]
METHODS += [("activation", "kNN"), ("log", "kNN")]


def labelled(chunks, feat, norm, cols):
    X = [features(feat, smooth(x[:, cols]), norm_sub(norm, cols)) for _, _, x in chunks]
    y = [np.full(len(f), c) for (c, _, _), f in zip(chunks, X)]
    return np.vstack(X), np.concatenate(y)


def norm_sub(norm, cols):
    return {k: [v[i] for i in cols] for k, v in norm.items()}


def evaluate(chunks, feat, kind, cols):
    """Learns from all folds but one, tests on that one, for every fold.
    Returns (quality 0..1, best softness, recall per class, most confused pair)."""
    folds = sorted({f for _, f, _ in chunks})
    truth, S = [], []
    for k in folds:
        train = [ch for ch in chunks if ch[1] != k]
        test = [ch for ch in chunks if ch[1] == k]
        if not train or not test:
            continue
        norm = norm_params([(c, f, x) for c, f, x in train])
        model = fit(kind, *labelled(train, feat, norm, cols))
        Xte, yte = labelled(test, feat, norm, cols)
        truth.append(yte)
        S.append(scores(model, Xte))
    if not S:
        return 0.0, 1.0, {}, None
    truth, S = np.concatenate(truth), np.vstack(S)
    idx = np.array([CLASSES.index(c) for c in truth])

    # Softness: the value whose percentages best match how often it was right.
    def nll(temp):
        return -np.log(softmax(S, temp)[np.arange(len(idx)), idx]).mean()
    temp = min(TEMPS, key=nll)

    guess = S.argmax(1)
    recall = {c: float((guess[idx == j] == j).mean()) for j, c in enumerate(CLASSES) if (idx == j).any()}
    quality = sum(recall.values()) / len(recall)       # each gesture counts equally
    mixed = {}
    for t, g in zip(idx, guess):
        if t != g:
            pair = tuple(sorted((CLASSES[t], CLASSES[g])))
            mixed[pair] = mixed.get(pair, 0) + 1
    worst = max(mixed, key=lambda p: mixed[p]) if mixed else None
    return quality, temp, recall, worst


def projection(X, y):
    """The 2D view that best separates the gestures (Fisher's discriminant)."""
    d = X.shape[1]
    mu = X.mean(0)
    Sw = np.diag(FLOOR * X.var(0) + 1e-6)
    Sb = np.zeros((d, d))
    for c in set(y):
        Xc = X[y == c]
        if len(Xc) > 2:
            Sw += np.cov(Xc.T).reshape(d, d) * len(Xc) / len(X)
        m = (Xc.mean(0) - mu)[:, None]
        Sb += m @ m.T * len(Xc) / len(X)
    vals, vecs = np.linalg.eig(np.linalg.solve(Sw, Sb))
    W = np.real(vecs[:, np.argsort(-np.real(vals))])
    W = np.hstack([W, np.zeros((d, 2))])[:, :2]
    W /= np.linalg.norm(W, axis=0) + 1e-12
    return mu, W


def train(chunks, channels, log=print):
    """Tries every method, keeps the best, and builds the final model.
    Never fails while any data arrived: a method that errors is just skipped."""
    cols = list(range(len(channels)))
    if len({f for _, f, _ in chunks}) < 2:             # one round only: test on half of each hold
        chunks = [(c, h, x[h * len(x) // 2:(h + 1) * len(x) // 2]) for c, _, x in chunks for h in (0, 1)]
    results = []
    for feat, kind in METHODS:
        try:
            results.append((evaluate(chunks, feat, kind, cols), feat, kind))
        except (np.linalg.LinAlgError, ValueError) as e:
            log(f"  {feat}/{kind}: skipped ({e})")
    if results:
        (quality, temp, recall, worst), feat, kind = max(results, key=lambda r: r[0][0])
    else:
        (quality, temp, recall, worst), feat, kind = (0.0, 5.0, {}, None), "volts", "LDA"

    log("Methods tried (tested on rounds they did not learn from):")
    for (q, _, _, _), f, k in sorted(results, key=lambda r: -r[0][0]):
        log(f"  {f + '/' + k:<16}{q:6.0%}" + ("   <- best" if (f, k) == (feat, kind) else ""))

    # Each sensor's value: how well the best method does without it.
    without = {}
    if len(channels) > 1:
        for i, name in enumerate(channels):
            keep = [j for j in cols if j != i]
            sub = [(c, f, x[:, keep]) for c, f, x in chunks]
            try:
                without[name] = evaluate(sub, feat, kind, list(range(len(keep))))[0]
            except (np.linalg.LinAlgError, ValueError):
                pass
        log("Without each sensor: " + ", ".join(f"{n} {q:.0%}" for n, q in without.items()))

    norm = norm_params(chunks)
    X, y = labelled(chunks, feat, norm, cols)
    model = fit(kind, X, y)
    mu, W = projection(X, y)
    step = max(1, len(X) // 1500)
    return {"channels": channels, "classes_all": CLASSES, "feature": feat, "kind": kind, "norm": norm, "model": model,
            "temp": temp, "quality": quality, "recall": recall,
            "confused": list(worst) if worst else None,
            "missing": [c for c in CLASSES if c not in set(y)],
            "without": without, "view": {"mu": mu.tolist(), "W": W.tolist()},
            "samples": {c: ((X[y == c][::step] - mu) @ W).round(3).tolist() for c in CLASSES if (y == c).any()}}


def probabilities(model, raw):
    """raw: one averaged reading (volts per sensor). Returns (probabilities, 2D view point)."""
    x = features(model["feature"], np.asarray(raw)[None, :], model["norm"])
    p = softmax(scores(model["model"], x), model["temp"])[0]
    view = (x[0] - np.array(model["view"]["mu"])) @ np.array(model["view"]["W"])
    return dict(zip(CLASSES, p)), view


def describe(model):
    """Two short lines about how good the calibration is."""
    q = model["quality"]
    rating = "good" if q >= 0.85 else "fair" if q >= 0.6 else "poor: treat the percentages as rough"
    line1 = f"Calibration quality {q:.0%} ({rating}; guessing would get {1 / len(CLASSES):.0%})."
    if model["recall"]:
        weak = min(model["recall"], key=lambda k: model["recall"][k])
        line1 += f"  Weakest: {weak} {model['recall'][weak]:.0%}."
    if model.get("confused"):
        line1 += f"  Most often mixed up: {model['confused'][0]} and {model['confused'][1]}."
    if model.get("missing"):
        line1 += f"  No data for: {', '.join(model['missing'])}."
    line2 = f"Method: {model['feature']}/{model['kind']}."
    if model.get("without"):
        line2 += "  Each sensor adds: " + ", ".join(
            f"{n} {100 * (q - w):+.0f}" for n, w in model["without"].items()) + " points."
    return line1 + "\n" + line2


# ---- The guided calibration -------------------------------------------------------

class Calibration:
    """Steps through relax and hold prompts and collects samples for each one."""

    def __init__(self, rounds, now):
        self.steps = [("rest", 0, FIRST_RELAX_S)]
        for r in range(rounds):
            order = GESTURES if r % 2 == 0 else GESTURES[::-1]   # alternate, so tiredness is shared
            for g in order:
                self.steps += [(g, r, HOLD_S), ("rest", r, RELAX_S)]
        self.single = rounds == 1          # then each hold is split in halves for testing
        self.index = 0
        self.started = now
        self.chunks = []

    @property
    def total_s(self):
        return sum(s[2] for s in self.steps)

    def prompt(self, now):
        cls, _, dur = self.steps[self.index]
        left = max(0.0, self.started + dur - now)
        step = f"step {self.index + 1}/{len(self.steps)}"
        if cls == "rest":
            nxt = next((s[0] for s in self.steps[self.index + 1:] if s[0] != "rest"), None)
            then = f"   next: {nxt.upper()}" if nxt else ""
            return f"RELAX your hand   {left:.1f} s   ({step}){then}"
        what = {"fist": "Make a FIST, firm", "spread": "SPREAD your fingers wide"}.get(
            cls, f"PINCH thumb + {cls.upper()} finger, firm")
        return f"{what} and steady   {left:.1f} s   ({step})"

    def tick(self, now, samples_between):
        """Returns True when the whole calibration is finished."""
        cls, fold, dur = self.steps[self.index]
        end = self.started + dur
        if now < end:
            return False
        x = samples_between(self.started + SKIP_S, end)
        if len(x):
            if self.single:
                half = len(x) // 2
                self.chunks += [(cls, 0, x[:half]), (cls, 1, x[half:])]
            else:
                self.chunks.append((cls, fold, x))
        self.index += 1
        self.started = end
        return self.index >= len(self.steps)


def save_data(chunks, channels):
    with open(DATA_FILE, "w") as f:
        json.dump({"channels": channels,
                   "chunks": [[c, k, x.round(4).tolist()] for c, k, x in chunks]}, f)


def load_data():
    with open(DATA_FILE) as f:
        d = json.load(f)
    return [(c, k, np.array(x)) for c, k, x in d["chunks"]], d["channels"]


def finish(chunks, channels, model_path):
    model = train(chunks, channels)
    with open(model_path, "w") as f:
        json.dump(model, f)
    print(describe(model) + f"\nSaved to {model_path}.")
    return model


# ---- Window -----------------------------------------------------------------------

def channel_names(reader):
    data, _ = reader.snapshot()
    return [n for n in data if n.startswith(("emg", "MyoWare"))]


def samples_between(reader, channels, t0, t1):
    """All lines with t0 <= t <= t1, as an array (n, channels)."""
    data, _ = reader.snapshot()
    cols = [[v for t, v in data.get(n, []) if t0 <= t <= t1] for n in channels]
    n = min(len(c) for c in cols)
    return np.array([c[:n] for c in cols]).T.reshape(n, len(channels))


def load_model(path, channels):
    try:
        with open(path) as f:
            model = json.load(f)
    except (OSError, ValueError):
        return None
    if (model.get("channels") != channels or model.get("feature") is None
            or set(model.get("classes_all", [])) != set(CLASSES)):
        print(f"{path} was made for other sensors or an older version: press g to recalibrate.")
        return None
    return model


def run(reader, channels, args):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    unbind_keys(plt, "g" + COMMAND_KEYS)               # g calibrates here; c and s go to the board
    colors = dict(zip(CLASSES, ["tab:gray", "tab:blue", "tab:orange", "tab:green", "tab:red", "tab:purple"]))

    fig = plt.figure(figsize=(11, 6.3))
    grid = fig.add_gridspec(2, 2, height_ratios=[0.28, 1], width_ratios=[1, 1])
    head = fig.add_subplot(grid[0, :])
    head.axis("off")
    prompt = head.text(0.0, 0.8, "", fontsize=15, weight="bold", transform=head.transAxes)
    keys = head.text(1.0, 0.8, "", fontsize=9, color="tab:gray", ha="right", transform=head.transAxes)
    info = head.text(0.0, 0.05, "", fontsize=10, color="tab:blue", transform=head.transAxes)
    board = head.text(1.0, 0.55, "", fontsize=10, color="tab:purple", ha="right", transform=head.transAxes)

    bars_ax = fig.add_subplot(grid[1, 0])
    bars = bars_ax.barh(CLASSES[::-1], [0] * len(CLASSES),
                        color=[colors[c] for c in CLASSES[::-1]])
    labels = [bars_ax.text(1, i, "", va="center", fontsize=11) for i in range(len(CLASSES))]
    bars_ax.set_xlim(0, 100)
    bars_ax.set_xlabel("how likely, %")
    bars_ax.set_title("Which gesture is it?", loc="left")

    cloud_ax = fig.add_subplot(grid[1, 1])
    cloud_ax.set_title("Calibration clouds, best 2D view; black dot = now", loc="left", fontsize=10)
    cloud_ax.set_xticks([])
    cloud_ax.set_yticks([])
    (now_dot,) = cloud_ax.plot([], [], "ko", ms=9, zorder=5)
    clouds = []

    state = {"model": load_model(args.model, channels), "cal": None}

    def draw_clouds():
        for c in clouds:
            c.remove()
        clouds.clear()
        model = state["model"]
        if not model:
            return
        pts_all = []
        for cls, pts in model["samples"].items():
            pts = np.array(pts)
            pts_all.append(pts)
            clouds.append(cloud_ax.scatter(pts[:, 0], pts[:, 1], s=6, alpha=0.35,
                                           color=colors[cls], label=cls))
        cloud_ax.legend(loc="upper left", fontsize=8, markerscale=2)
        allpts = np.vstack(pts_all)
        lo, hi = allpts.min(0), allpts.max(0)
        pad = 0.1 * (hi - lo) + 0.05
        cloud_ax.set_xlim(lo[0] - pad[0], hi[0] + pad[0])   # autoscale ignores scatter points
        cloud_ax.set_ylim(lo[1] - pad[1], hi[1] + pad[1])

    def now_s():
        return time.monotonic() - reader.t0

    def update(_frame=None):
        now = now_s()
        cal = state["cal"]
        if cal:
            if cal.tick(now, lambda a, b: samples_between(reader, channels, a, b)):
                state["cal"] = None
                if cal.chunks:
                    prompt.set_text("Working out the best method...")
                    fig.canvas.draw_idle()
                    save_data(cal.chunks, channels)
                    state["model"] = finish(cal.chunks, channels, args.model)
                    draw_clouds()
                else:
                    print("No data arrived during calibration: is the board still sending?")
            else:
                prompt.set_text(cal.prompt(now))
        model = state["model"]
        if not state["cal"]:
            prompt.set_text("Press g to calibrate the gestures (about 80 s)" if not model
                            else "Pinch away.  Press g to recalibrate.")
        keys.set_text("Mistake? g = start over,  Esc = cancel" if state["cal"]
                      else "g = pinch calibration,  s = shake calibration")
        last = reader.last_status
        board.set_text("Board: " + last.lstrip("# ")[:90] if last else "")
        info.set_text(describe(model) if model else "Not calibrated yet.")

        x = samples_between(reader, channels, now - SMOOTH / 100 - 0.05, now)[-SMOOTH:]
        if len(x) and model:
            p, view = probabilities(model, x.mean(0))
            for i, cls in enumerate(CLASSES[::-1]):
                v = 100 * p[cls]
                bars[i].set_width(v)
                labels[i].set_text(f" {v:.0f}%")
                labels[i].set_x(min(v, 85))
            now_dot.set_data([view[0]], [view[1]])
        return []

    # g starts calibration, or throws away the one in progress and starts again.
    # Esc cancels it and keeps the previous calibration.
    def on_key(event):
        if event.key == "g":
            restart = state["cal"] is not None
            state["cal"] = Calibration(args.rounds, now_s())
            print(("Restarted. " if restart else "") +
                  f"Calibrating, {state['cal'].total_s:.0f} s. Follow the prompts in the window.")
        elif event.key and event.key in COMMAND_KEYS:
            reader.send(event.key)                         # handled by the board
        elif event.key == "escape" and state["cal"]:
            state["cal"] = None
            print("Calibration cancelled; the previous one is still in use.")

    fig.canvas.mpl_connect("key_press_event", on_key)
    draw_clouds()
    fig.tight_layout()
    anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)  # noqa: F841

    # Second window: plot.py's live line graphs of every signal (c and s work there too).
    lines_fig, lines_update = build_figure(reader)
    lines_anim = FuncAnimation(lines_fig, lines_update, interval=100, cache_frame_data=False)  # noqa: F841
    plt.show()


def main():
    ap = argparse.ArgumentParser(description="Pinch recognition with live percentages.")
    ap.add_argument("--port", help="serial port, for example COM5")
    ap.add_argument("--rounds", type=int, default=DEFAULT_ROUNDS,
                    help=f"times through the pinches (default {DEFAULT_ROUNDS})")
    ap.add_argument("--model", default=MODEL_FILE, help=f"calibration file (default {MODEL_FILE})")
    ap.add_argument("--analyze", action="store_true",
                    help=f"no board: re-run the method search on {DATA_FILE}")
    args = ap.parse_args()
    args.rounds = max(1, args.rounds)

    if args.analyze:
        try:
            chunks, channels = load_data()
        except OSError:
            sys.exit(f"No {DATA_FILE} yet: calibrate once with the board first.")
        finish(chunks, channels, args.model)
        return

    port = args.port or find_port()
    try:
        reader = Reader(port)
    except Exception as e:
        sys.exit(f"Couldn't open {port}: {e}\nIs another serial monitor (or plot.py) still open?")
    reader.start()
    deadline = time.monotonic() + 10
    while not channel_names(reader) and time.monotonic() < deadline:
        time.sleep(0.1)
    channels = channel_names(reader)
    if not channels:
        reader.close()
        sys.exit("No emg data arrived. Is the clench program on the board?")
    print(f"Reading {port}: {', '.join(channels)}. Close the window to stop.")
    run(reader, channels, args)
    reader.close()


if __name__ == "__main__":
    main()
