#!/usr/bin/env python3
"""Gesture Blaster: a small tkinter game driven by the EMG band.

Targets labelled with a gesture drift down. Hold the matching gesture briefly
to blast the lowest target of that kind; keep holding to blast the next one.
It is forgiving: a gesture that only somewhat looks like a target on screen
still counts. Shake your hand (board shake flag) for a bomb that clears the
screen. A target reaching the bottom costs a life; after 6 the game is over:
press R or make a fist to restart.

    python tools/game.py              # uses the board and pinch_model.json
    python tools/game.py --keyboard   # no board: keys 1-5 and space

Without pinch_model.json only the board's clench (as FIST) and shake work.
Calibrate first with tools/pinch.py (press g there). Close pinch.py and
plot.py before starting: only one program can hold the serial port.
"""
import argparse
import os
import random
import sys
import time
import tkinter as tk

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pinch                                                  # noqa: E402
from plot import Reader, find_port                            # noqa: E402

# ---- Settings ------------------------------------------------------------------
# How often each target appears. Pinches can be unreliable, so fist and spread
# are weighted more. Set a weight to 0 to leave that gesture out.
TARGET_MIX = {"fist": 4, "spread": 4, "index": 1, "middle": 1, "ring": 1}
# Forgiving on purpose: a gesture only has to look somewhat like a target that is
# on screen right now, not be the band's clear first choice.
FORGIVE_PROB = 0.25    # a target's gesture counts at this probability or more...
MAX_REST = 0.6         # ...unless the band is quite sure the hand is relaxed
MIN_PROB = 0.4         # any other gesture counts when it is the most likely and above this
HOLD_S = 0.15          # held this long to fire
REFIRE_S = 0.35        # keep holding to fire again (clears several targets in a row)
RESCUE_ZONE = 0.7      # a target below 70% of the screen height is blasted by ANY
                       # gesture (the band just has to see the hand doing something)
BOMB_COOLDOWN_S = 4.0
LIVES = 6
START_SPEED = 65.0     # pixels per second
SPEEDUP = 2.0          # extra pixels per second, per second played
START_GAP_S = 1.8      # seconds between new targets
MIN_GAP_S = 0.7
W, H = 900, 650
COLORS = {"fist": "#ff5c5c", "spread": "#b07cff", "index": "#4da6ff",
          "middle": "#ffa64d", "ring": "#4dd97a", "rest": "#888888"}
KEYS = {"1": "index", "2": "middle", "3": "ring", "4": "fist", "5": "spread"}
MODEL_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), pinch.MODEL_FILE)


# ---- Game state (no tkinter here, so it can be tested on its own) ---------------

class Game:
    def __init__(self, kinds, seed=None):
        self.kinds = [k for k in kinds if TARGET_MIX.get(k, 0) > 0] or ["fist"]
        self.rng = random.Random(seed)
        self.reset()

    def reset(self):
        self.targets = []          # dicts: kind, x, y
        self.score = 0
        self.lives = LIVES
        self.t = 0.0
        self.next_spawn = 0.5
        self.over = False
        self.last_bomb = -BOMB_COOLDOWN_S
        self.flash = []            # (text, x, y, until) little pop-ups

    def speed(self):
        return START_SPEED + SPEEDUP * self.t

    def bomb_ready(self):
        return self.t - self.last_bomb >= BOMB_COOLDOWN_S

    def tick(self, dt, fired=None, shake=False):
        """Advance dt seconds. fired: a gesture that was just confirmed, or None."""
        if self.over:
            return
        self.t += dt
        if self.t >= self.next_spawn:
            weights = [TARGET_MIX[k] for k in self.kinds]
            kind = self.rng.choices(self.kinds, weights)[0]
            self.targets.append({"kind": kind, "x": self.rng.uniform(90, W - 90), "y": 60.0})
            gap = max(MIN_GAP_S, START_GAP_S - 0.02 * self.t)
            self.next_spawn = self.t + gap
        for tg in self.targets:
            tg["y"] += self.speed() * dt
        if fired and not any(tg["kind"] == fired for tg in self.targets):
            # Rescue: a gesture with no matching target (or just "any" movement)
            # still saves the lowest target once it is near the bottom.
            low = [tg for tg in self.targets if tg["y"] >= RESCUE_ZONE * H]
            fired = max(low, key=lambda tg: tg["y"])["kind"] if low else None
        if fired:
            hits = [tg for tg in self.targets if tg["kind"] == fired]
            if hits:
                low = max(hits, key=lambda tg: tg["y"])
                self.targets.remove(low)
                self.score += 10
                self.flash.append(("+10", low["x"], low["y"], self.t + 0.6))
        if shake and self.bomb_ready() and self.targets:
            self.score += 5 * len(self.targets)
            self.flash.append((f"BOOM +{5 * len(self.targets)}", W / 2, H / 2, self.t + 1.0))
            self.targets = []
            self.last_bomb = self.t
        for tg in [tg for tg in self.targets if tg["y"] >= H - 40]:
            self.targets.remove(tg)
            self.lives -= 1
        self.flash = [f for f in self.flash if f[3] > self.t]
        if self.lives <= 0:
            self.over = True


class Holder:
    """Turns a stream of recognized gestures into one 'fired' event per hold."""

    def __init__(self):
        self.current, self.since, self.next_fire = None, 0.0, 0.0

    def update(self, gesture, now):
        if gesture != self.current:
            self.current, self.since, self.next_fire = gesture, now, now + HOLD_S
        if gesture and gesture != "rest" and now >= self.next_fire:
            self.next_fire = now + REFIRE_S   # still holding: fire again a bit later
            return gesture
        return None


# ---- Inputs ------------------------------------------------------------------------

class BoardInput:
    """Reads the band. sense() -> (gesture or None, label for the screen, shake)."""

    def __init__(self, reader):
        self.reader = reader
        self.channels = ["emg1", "emg2", "emg3"]
        deadline = time.monotonic() + 5
        while not pinch.channel_names(reader) and time.monotonic() < deadline:
            time.sleep(0.1)
        self.channels = pinch.channel_names(reader) or self.channels
        self.model = pinch.load_model(MODEL_PATH, self.channels)

    def latest(self, name):
        data, _ = self.reader.snapshot()
        q = data.get(name)
        return q[-1][1] if q else 0.0

    def sense(self, wanted=()):
        """wanted: gestures of the targets on screen; these count more easily."""
        now = time.monotonic() - self.reader.t0
        shake = self.latest("shake") > 0.5
        if self.model:
            x = pinch.samples_between(self.reader, self.channels, now - pinch.SMOOTH / 100 - 0.05, now)[-pinch.SMOOTH:]
            if not len(x):
                return None, "no data", shake
            probs, _ = pinch.probabilities(self.model, x.mean(0))
            best = max(probs, key=probs.get)
            label = f"{best.upper()} {probs[best]:.0%}"
            near = [k for k in wanted if k in probs]
            if near and probs.get("rest", 0) < MAX_REST:
                k = max(near, key=probs.get)
                if probs[k] >= FORGIVE_PROB:
                    return k, f"{label}   (counts as {k.upper()})" if k != best else label, shake
            if best != "rest" and probs[best] >= MIN_PROB:
                return best, label, shake
            return ("any" if probs.get("rest", 1) < 0.5 else None), label, shake
        clench = self.latest("clench") > 0.5
        return ("fist" if clench else None), ("FIST (clench)" if clench else "rest"), shake


class KeyInput:
    """Keyboard stand-in: holding a key = holding a gesture."""

    def __init__(self):
        self.down = {}             # key -> time last seen down (key repeat keeps it fresh,
                                   # and a quick tap still counts as a short hold)
        self.space = False

    def press(self, key):
        if key == "space":
            self.space = True
        elif key in KEYS:
            self.down[key] = time.monotonic()

    def sense(self, wanted=()):
        shake, self.space = self.space, False
        held = [k for k, t in self.down.items() if time.monotonic() - t < 0.6]
        if held:
            g = KEYS[max(held, key=self.down.get)]
            return g, f"{g.upper()} (key)", shake
        return None, "rest", shake


# ---- Window ------------------------------------------------------------------------

class App:
    def __init__(self, root, source, note, kinds, reader=None):
        self.root, self.source, self.note, self.reader = root, source, note, reader
        self.game, self.holder = Game(kinds), Holder()
        self.last = time.monotonic()
        root.title("Gesture Blaster")
        self.cv = tk.Canvas(root, width=W, height=H, bg="#14141f", highlightthickness=0)
        self.cv.pack()
        root.bind("<KeyPress>", self.on_key)
        root.protocol("WM_DELETE_WINDOW", self.quit)

    def on_key(self, e):
        if e.keysym == "Escape":
            self.quit()
        elif e.keysym.lower() == "r" and self.game.over:
            self.game.reset()
        elif isinstance(self.source, KeyInput):
            self.source.press(e.keysym)

    def quit(self):
        if self.reader:
            self.reader.close()
            self.reader = None
        self.root.destroy()

    def step(self):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        wanted = {"fist"} if self.game.over else {tg["kind"] for tg in self.game.targets}
        gesture, label, shake = self.source.sense(wanted)
        fired = self.holder.update(gesture, now)
        if self.game.over:
            if fired == "fist":
                self.game.reset()
        else:
            self.game.tick(dt, fired, shake)
        self.draw(gesture, label)

    def loop(self):
        try:
            self.step()
        except tk.TclError:
            return                 # window closed
        self.root.after(33, self.loop)

    def draw(self, gesture, label):
        cv, g = self.cv, self.game
        cv.delete("all")
        cv.create_line(0, H - 40, W, H - 40, fill="#ff3b3b", width=3, dash=(8, 6))
        for tg in g.targets:
            c = COLORS[tg["kind"]]
            x, y = tg["x"], tg["y"]
            cv.create_oval(x - 62, y - 30, x + 62, y + 30, fill=c, outline="white", width=2)
            cv.create_text(x, y, text=tg["kind"].upper(), fill="black", font=("Arial", 18, "bold"))
        for text, x, y, _ in g.flash:
            cv.create_text(x, y, text=text, fill="#ffe14d", font=("Arial", 26, "bold"))
        cv.create_text(16, 20, anchor="w", text=f"SCORE {g.score}", fill="white", font=("Arial", 22, "bold"))
        cv.create_text(W - 16, 20, anchor="e", text="LIVES " + "♥ " * g.lives,
                       fill="#ff5c5c", font=("Arial", 22, "bold"))
        bomb = "BOMB READY (shake)" if g.bomb_ready() else f"bomb in {BOMB_COOLDOWN_S - (g.t - g.last_bomb):.0f} s"
        cv.create_text(W / 2, 20, text=bomb, fill="#ffe14d" if g.bomb_ready() else "#777",
                       font=("Arial", 14, "bold"))
        # Live gesture bar: what the band sees right now, and hold progress.
        cv.create_rectangle(0, H - 36, W, H, fill="#22223a", outline="")
        cv.create_text(16, H - 18, anchor="w", text="Seeing: " + label,
                       fill=COLORS.get(gesture or "rest", "white"), font=("Arial", 16, "bold"))
        if self.holder.current and self.holder.current != "rest":
            frac = min(1.0, (time.monotonic() - self.holder.since) / HOLD_S)
            cv.create_rectangle(W - 260, H - 28, W - 260 + 240 * frac, H - 10,
                                fill=COLORS.get(self.holder.current, "white"), outline="")
            cv.create_rectangle(W - 260, H - 28, W - 20, H - 10, outline="white")
        if self.note:
            cv.create_text(W / 2, 56, text=self.note, fill="#ffcc66", font=("Arial", 12), width=W - 40)
        if g.over:
            cv.create_text(W / 2, H / 2 - 40, text="GAME OVER", fill="white", font=("Arial", 54, "bold"))
            cv.create_text(W / 2, H / 2 + 20, text=f"Score {g.score}", fill="#ffe14d", font=("Arial", 30, "bold"))
            cv.create_text(W / 2, H / 2 + 70, text="Press R or make a fist to restart",
                           fill="white", font=("Arial", 18))


def open_board():
    """Returns (reader or None, message). Never opens a window or exits."""
    try:
        port = find_port()
    except SystemExit:
        return None, "No board found: keyboard mode (1-5 = index, middle, ring, fist, spread; space = shake)."
    try:
        reader = Reader(port)
    except Exception as e:
        print(f"Couldn't open {port}: {e}")
        return None, (f"Couldn't open {port}: another program (pinch.py or plot.py) probably has it open. "
                      "Close it and restart. Keyboard mode for now (1-5, space).")
    reader.start()
    return reader, ""


def main():
    ap = argparse.ArgumentParser(description="Gesture Blaster, an EMG band game.")
    ap.add_argument("--keyboard", action="store_true", help="play with keys 1-5 and space, no board")
    args = ap.parse_args()

    reader, note = (None, "Keyboard mode: 1-5 = index, middle, ring, fist, spread; space = shake.") \
        if args.keyboard else open_board()
    kinds = list(TARGET_MIX)
    if reader:
        source = BoardInput(reader)
        if not source.model:
            note = "Run tools/pinch.py and press g to calibrate gestures first. Using clench (FIST) and shake only."
            kinds = ["fist"]
    else:
        source = KeyInput()
    root = tk.Tk()
    app = App(root, source, note, kinds, reader)
    app.loop()
    try:
        root.mainloop()
    finally:
        if app.reader:
            app.reader.close()


if __name__ == "__main__":
    main()
