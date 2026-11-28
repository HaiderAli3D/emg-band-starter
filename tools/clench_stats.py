#!/usr/bin/env python3
"""Clench statistics from a CSV recorded with  python tools/plot.py --save run.csv

    python tools/clench_stats.py run.csv              # clench program (emg, or emg1 and emg2)
    python tools/clench_stats.py run.csv --col MyoWare1   # a test_emg recording

Prints the rest and peak levels, how many clenches it finds, and ON/OFF
thresholds to try in src/clench.cpp. Start --save after calibrating: a
recalibration in the middle of a recording counts as one extra clench.
Standard library only.
"""
import argparse
import csv
import sys

ON_NOW, OFF_NOW = 0.40, 0.25    # the values in src/clench.cpp today
HOLD_ROWS = 9                   # 80 ms above ON at 100 lines a second, as the board counts it


def pct(values, p):
    """The value below which a fraction p of the values lie."""
    s = sorted(values)
    return s[round(p * (len(s) - 1))]


def detect(level, on, off):
    """Same rule as the board: ON after HOLD_ROWS rows above on, OFF below off.
    Returns the peak level of each clench."""
    peaks, above, active = [], 0, False
    for x in level:
        if active:
            peaks[-1] = max(peaks[-1], x)
            if x < off:
                active = False
        else:
            above = above + 1 if x > on else 0
            if above >= HOLD_ROWS:
                active, above = True, 0
                peaks.append(x)
    return peaks


def round05(x):
    return round(x * 20) / 20


def main():
    ap = argparse.ArgumentParser(description="Clench statistics from a plot.py --save CSV.")
    ap.add_argument("csv")
    ap.add_argument("--col", help="voltage column (default: every emg column, else the first one)")
    args = ap.parse_args()

    with open(args.csv, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit("The file has no data rows.")
    cols = [c for c in rows[0] if c != "t"]
    if args.col:
        chans = [args.col]
    else:
        chans = [c for c in cols if c.startswith("emg")] or cols[:1]
    for c in chans:
        if c not in cols:
            sys.exit(f"No column {c!r}. Columns: {', '.join(cols)}")

    rows = [r for r in rows if all(r.get(c) not in (None, "") for c in chans)]
    secs = float(rows[-1]["t"]) - float(rows[0]["t"]) if "t" in rows[0] else len(rows) / 100
    print(f"{args.csv}: {secs:.1f} s, {len(rows)} lines, columns {', '.join(chans)}")

    # Each channel's 0..1 level: the board's own when it was recorded (the
    # thresholds compare against it), else this channel normalized here.
    levels = []
    for c in chans:
        v = [float(r[c]) for r in rows]
        rest, peak = pct(v, 0.10), pct(v, 0.99)    # percentiles ignore stray spikes
        print(f"{c:<6} rest {rest:.3f} V, peak {peak:.3f} V")
        lc = "level" + c[3:]
        if lc in cols and c.startswith("emg"):
            levels.append([float(r[lc]) for r in rows])
        elif peak - rest >= 0.2:
            levels.append([min(1.0, max(0.0, (x - rest) / (peak - rest))) for x in v])
    if not levels:
        print("no clenches found (the signal never rises 0.2 V above rest)")
        return
    # Same rule as the board: a clench counts on whichever channel is higher.
    level = [max(xs) for xs in zip(*levels)]

    # How high a relaxed arm wanders: only clearly relaxed samples, so the
    # rising and falling edges of clenches don't count as noise.
    calm = pct(level, 0.10) + 0.15
    quiet = [x for x in level if x <= calm]
    noise = pct(quiet, 0.99)

    # Find clenches with thresholds just above the noise, then aim between the
    # noise and the softer clenches (20th percentile of the clench peaks).
    peaks = detect(level, noise + 0.10, noise + 0.05)
    if not peaks:
        print("no clenches found")
        return
    soft = pct(peaks, 0.20)
    on = round05(noise + 0.5 * (soft - noise))
    off = min(round05(noise + 0.25 * (soft - noise)), on - 0.05)

    print(f"clenches     {len(peaks)} (softer ones peak at level {soft:.2f}, "
          f"relaxed noise up to {noise:.2f})")
    if "clench" in cols:
        flags = [float(r["clench"]) for r in rows]
        board = sum(1 for a, b in zip(flags, flags[1:]) if a < 0.5 <= b)
        print(f"board saw    {board} (clench column)")
    print(f"now          ON_LEVEL {ON_NOW:.2f}  OFF_LEVEL {OFF_NOW:.2f}  "
          f"-> {len(detect(level, ON_NOW, OFF_NOW))} clenches")
    print(f"suggested    ON_LEVEL {on:.2f}  OFF_LEVEL {off:.2f}  "
          f"-> {len(detect(level, on, off))} clenches")
    if soft - noise < 0.15:
        print("warning: clench and rest overlap. Press the pads down or turn the gain up a little.")


if __name__ == "__main__":
    main()
