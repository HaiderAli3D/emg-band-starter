#!/usr/bin/env python3
"""Live plot for the EMG Band test programs.

Reads "name:value,name:value" lines from the board over USB and draws one strip
per signal for the last 10 seconds. Lines starting with # are status messages
from the board; they are printed here in the terminal.

    python tools/plot.py                   # finds the board by itself
    python tools/plot.py --port COM5       # or name the port (Mac: /dev/cu.usbmodem101)
    python tools/plot.py --save run.csv    # also record everything to a CSV file

Press c in the plot window to recalibrate the clench, or s to calibrate
shaking (the keys are sent to the board). The latest status line is also shown at the bottom of the window.

Needs:  pip install pyserial matplotlib
Close any other serial monitor first: only one program can open the port.
"""
import argparse
import collections
import csv
import re
import sys
import threading
import time

import serial
from serial.tools import list_ports

WINDOW_S = 10                       # seconds of history on screen
PEAK_S = 2                          # the "peak" readout looks back this far
GUIDES = ("target", "top")          # drawn as dashed lines, not as their own strip
HIDDEN = ("hg", "bg")               # gravity directions for tools/arm.py: recorded, not drawn
FLAGS = ("clench", "shake")         # 0/1 signals: drawn as a thin on/off strip
MOTION = ("hand", "bicep")          # shake scores: autoscaled, no units
LEVEL_PREFIX = "level"              # 0..1 signals: own 0..1 axis, no volts
COMMAND_KEYS = "cs"                 # keys sent to the board: c clench calibration, s shake calibration
KNOWN_VIDS = (0x303A, 0x2886, 0x2341, 0x1A86)   # Espressif, Seeed, Arduino, CH340


def find_port():
    ports = [p for p in list_ports.comports() if p.vid is not None]
    for vid in KNOWN_VIDS:                  # in this order: the XIAO's Espressif chip first
        for p in ports:
            if p.vid == vid:
                return p.device
    if len(ports) == 1:
        return ports[0].device
    names = ", ".join(p.device for p in ports) or "none"
    sys.exit(f"Couldn't pick a port by myself (USB serial ports seen: {names}). "
             "Pass one with --port.")


def parse(line):
    """'a:1.0,b:2' -> {'a': 1.0, 'b': 2.0}, or None if the line isn't data."""
    values = {}
    for token in re.split(r"[,\s]+", line.strip()):
        name, sep, text = token.partition(":")
        if not sep or not name:
            return None
        try:
            values[name] = float(text)
        except ValueError:
            return None
    return values or None


class Reader(threading.Thread):
    """Reads the port in the background and keeps the last WINDOW_S seconds."""

    def __init__(self, port, save_path=None):
        super().__init__(daemon=True)
        # write_timeout: a key press must never hang the window if the board stops reading
        self.ser = serial.Serial(port, 115200, timeout=1, write_timeout=0.5)
        self.lock = threading.Lock()
        self.series = {}            # name -> deque of (t, value), in arrival order
        self.guides = {}            # "target" / "top" -> volts
        self.t0 = time.monotonic()
        self.last_status = None
        self.save_path = save_path
        self.csv_file = None
        self.csv_writer = None
        self.lost = False
        self.stopping = False
        self.skip_first = True      # the first line may be a stale half line from before we opened

    def run(self):
        while not self.stopping:
            try:
                raw = self.ser.readline()
            except Exception:                       # unplugged, reset, or we closed it
                if not self.stopping:
                    self.lost = True
                    print("Lost the board: unplugged or reset? Restart this script.")
                return
            line = raw.decode("ascii", errors="replace").strip()
            if line:
                self.handle(line)

    def handle(self, line):
        if line.startswith("#"):
            if line != self.last_status:            # print each new status once
                print(line.lstrip("# "))
                self.last_status = line
            return
        values = parse(line)
        if values is None:
            print(line)                             # anything else the board says
            return
        if self.skip_first:                         # it would fix the strips and CSV columns
            self.skip_first = False
            return
        t = time.monotonic() - self.t0
        with self.lock:
            for name, v in values.items():
                if name in GUIDES:
                    self.guides[name] = v
                else:
                    q = self.series.setdefault(name, collections.deque())
                    q.append((t, v))
                    while q and q[0][0] < t - WINDOW_S - 1:
                        q.popleft()
        if self.save_path and not self.stopping:
            self.save(t, values)

    def save(self, t, values):
        if self.csv_writer is None:
            self.csv_file = open(self.save_path, "w", newline="", buffering=1)  # flushed per line
            fields = ["t"] + [k for k in values if k not in GUIDES]
            self.csv_writer = csv.DictWriter(self.csv_file, fields, extrasaction="ignore")
            self.csv_writer.writeheader()
        self.csv_writer.writerow({"t": round(t, 4), **values})

    def send(self, text):
        try:
            self.ser.write(text.encode("ascii"))
        except (serial.SerialException, serial.SerialTimeoutException):
            print(f"Couldn't send {text!r} to the board.")

    def snapshot(self):
        with self.lock:
            return {k: list(q) for k, q in self.series.items()}, dict(self.guides)

    def close(self):
        self.stopping = True
        if self.csv_file:
            self.csv_file.close()
        self.ser.close()


def unbind_keys(plt, keys):
    """Stops matplotlib's own shortcuts from using these keys."""
    for name, bound in plt.rcParams.items():
        if name.startswith("keymap.") and isinstance(bound, list):
            for key in keys:
                if key in bound:
                    bound.remove(key)


def build_figure(reader):
    """One strip per signal. Returns (figure, update function)."""
    import matplotlib.pyplot as plt

    data, guides = reader.snapshot()
    names = [n for n in data if not n.startswith(HIDDEN)]
    top = guides.get("top")
    target = guides.get("target")

    def kind(name):
        if name in FLAGS:
            return "flag"                           # 0/1, short strip
        if name.startswith(LEVEL_PREFIX):
            return "level"                          # 0..1
        if name in MOTION:
            return "auto"
        return "volts" if top else "auto"           # as before: volts axis, or autoscale

    kinds = {name: kind(name) for name in names}
    heights = [0.45 if kinds[n] == "flag" else 1.0 for n in names]
    fig, axes = plt.subplots(len(names), 1, sharex=True, squeeze=False,
                             figsize=(10, 1.5 * sum(heights) + 1.4),
                             gridspec_kw={"height_ratios": heights})
    axes = axes[:, 0]
    lines = {}
    for ax, name in zip(axes, names):
        k = kinds[name]
        (lines[name],) = ax.plot([], [], lw=2 if k == "flag" else 1.3,
                                 drawstyle="steps-post" if k == "flag" else "default")
        ax.grid(True, alpha=0.3)
        ax.tick_params(labelsize=8)
        if k == "volts":
            ax.set_ylim(0, top * 1.08)
            if target is not None:
                ax.axhline(target, ls="--", lw=0.9, color="tab:green")
            ax.axhline(top, ls=":", lw=0.9, color="tab:red")
        elif k == "level":
            ax.set_ylim(-0.05, 1.05)
        elif k == "flag":
            ax.set_ylim(-0.2, 1.2)
            ax.set_yticks([0, 1], ["off", "on"])
    axes[-1].set_xlabel("seconds")
    if top and target is not None:
        heading = "Green dashes: aim hard squeezes here.  Red dots: the top of the range."
    elif top:
        heading = "Red dots: the top of the range."
    else:
        heading = "Live signals"
    fig.suptitle(heading, fontsize=9)
    # The latest "#" line from the board, so prompts like "relax..." show on screen.
    status = fig.text(0.01, 0.01, "", fontsize=10, color="tab:blue")

    def update(_frame=None):
        data, _ = reader.snapshot()
        now = time.monotonic() - reader.t0
        for ax, name in zip(axes, names):
            pts = data.get(name)
            if not pts:
                continue
            t, v = zip(*pts)
            lines[name].set_data(t, v)
            k = kinds[name]
            if k == "flag":
                ax.set_title(f"{name}    {'ON' if v[-1] >= 0.5 else 'off'}", loc="left", fontsize=9)
                continue
            unit = " V" if k == "volts" else ""
            recent = [y for x, y in pts if x >= now - PEAK_S] or [v[-1]]
            title = f"{name}    now {v[-1]:.2f}{unit}    peak {max(recent):.2f}{unit}"
            if k == "volts" and max(recent) >= top - 0.05:
                title += "    hitting the top: turn the gain knob down a little"
            ax.set_title(title, loc="left", fontsize=9)
            if k == "auto":
                ax.relim()
                ax.autoscale_view(scalex=False)
        axes[-1].set_xlim(max(0.0, now - WINDOW_S), max(float(WINDOW_S), now))
        last = reader.last_status
        status.set_text("Board: " + last.lstrip("# ") if last
                        else "Press c to calibrate the clench, s to calibrate shaking")
        return list(lines.values())

    def on_key(event):
        if event.key and event.key in COMMAND_KEYS:
            reader.send(event.key)

    fig.canvas.mpl_connect("key_press_event", on_key)
    fig.tight_layout(rect=(0, 0.04, 1, 1))          # leave room for the status text
    return fig, update


def main():
    ap = argparse.ArgumentParser(description="Live plot for the EMG Band test programs.")
    ap.add_argument("--port", help="serial port, for example COM5 or /dev/ttyACM0")
    ap.add_argument("--save", metavar="FILE.csv", help="also record every line to a CSV file")
    args = ap.parse_args()

    port = args.port or find_port()
    try:
        reader = Reader(port, args.save)
    except serial.SerialException as e:
        sys.exit(f"Couldn't open {port}: {e}\nIs another serial monitor still open?")
    reader.start()
    print(f"Reading {port}. Close the plot window to stop.")

    deadline = time.monotonic() + 10
    while not reader.series and time.monotonic() < deadline and not reader.lost:
        time.sleep(0.1)
    if not reader.series:
        reader.close()
        sys.exit("No data arrived. Is a test program uploaded, and is the board on this port?")

    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    # matplotlib has its own uses for c and s ("back", "save"); here they go to the board.
    unbind_keys(plt, COMMAND_KEYS)
    fig, update = build_figure(reader)
    anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)  # noqa: F841
    plt.show()
    reader.close()
    if args.save:
        print(f"Saved to {args.save}")


if __name__ == "__main__":
    main()
