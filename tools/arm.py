#!/usr/bin/env python3
"""Drive an SO-ARM101 (LeRobot follower) with the EMG band.

    Open Robot Arm.bat         (runs this with the SO-ARM101 LeRobot Python)

What moves what:
  shoulder_lift  follows your upper arm (bicep IMU tilt)
  elbow_flex     follows your forearm and hand (hand IMU tilt, minus the shoulder part)
  wrist_flex     follows the twist of your hand (palm down = straight, thumb up = tilted)
  gripper        FIST closes it, SPREAD opens it (EMG gestures, or the board's clench)
  shoulder_pan and wrist_roll hold still.

Keys in the window:
  m      motion calibration (about 20 s, four poses; saved to arm_motion.json)
  space  start / pause the arm (it starts paused; paused = holds its position)
  1 2 3  flip the direction of shoulder, elbow, wrist;  4 flips the gripper
  + -    more / less movement per degree of your arm
  Esc    quit (the arm stays powered where it is)

The arm's calibration is read from its own servos (saved to
arm_calibration/emg_follower.json for reference), so it always matches the arm.
Torque comes on gently: each servo starts at its present position, with its
speed and acceleration capped.
"""
import argparse
import json
import os
import sys
import time
import tkinter as tk

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import pinch                                   # noqa: E402
from plot import Reader, find_port             # noqa: E402

JOINTS = ["shoulder_lift", "elbow_flex", "wrist_flex"]
ALL = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ROBOT_ID = "emg_follower"
CAL_DIR = os.path.join(ROOT, "arm_calibration")
MOTION_FILE = os.path.join(ROOT, "arm_motion.json")
RATE_HZ = 50
MAX_DEG_S = 60.0         # joints never move faster than this
START_DEG_S = 30.0       # gentler for the first 3 s after starting
SMOOTH = 0.25            # 0..1, higher = follows faster (per 20 ms step)
MARGIN_DEG = 5.0         # stay this far inside each joint's calibrated range
GRIP_RATE = 120.0        # gripper % per second while fist / spread is held
GRIP_PROB = 0.35         # fist or spread counts at this probability (forgiving)
# Motion calibration: each pose has three phases. READY shows what comes next,
# MOVE is the time to get there, HOLD records (keep still).
READY_S, MOVE_S, HOLD_S = 2.0, 2.5, 2.0
FIRST_READY_S = 4.0      # longer before the very first pose
# name, title, what to do, drawing: (upper arm deg forward from hanging down,
# forearm deg up from horizontal, thumb up?)
POSES = [
    ("start", "START POSE",
     "Upper arm hanging by your side.  Elbow bent 90 deg: forearm points straight forward.  Palm DOWN.",
     (0, 0, False)),
    ("shoulder", "RAISE YOUR UPPER ARM",
     "From the start pose, lift your whole upper arm forward about 45 deg.  Keep the elbow at 90 deg.",
     (45, 45, False)),
    ("elbow", "RAISE YOUR FOREARM",
     "Upper arm back down by your side.  Now lift your forearm up about 45 deg (bend the elbow more).",
     (0, 45, False)),
    ("wrist", "TWIST YOUR HAND",
     "Back to the start pose.  Then twist your hand so the THUMB points UP (palm facing inwards).",
     (0, 0, True)),
]


# ---- Angles from gravity -----------------------------------------------------------

def unit(v):
    v = np.asarray(v, float)
    return v / (np.linalg.norm(v) + 1e-9)


def angle_about(axis, g0, g):
    """Signed angle (deg) that turns gravity g0 into g, about axis (all sensor frame)."""
    a = unit(axis)
    p0 = unit(g0 - a * (a @ g0))
    p = unit(g - a * (a @ g))
    return float(np.degrees(np.arctan2(a @ np.cross(p0, p), p0 @ p)))


def build_motion(poses):
    """poses: {name: (hand gravity, bicep gravity)} from the four calibration poses."""
    h0, b0 = (unit(v) for v in poses["start"])
    hs, bs = (unit(v) for v in poses["shoulder"])
    he, _ = (unit(v) for v in poses["elbow"])
    hw, _ = (unit(v) for v in poses["wrist"])
    # Each axis is the one that turns the start pose into the moved pose. A tiny
    # movement still gives an axis (a poor calibration beats none).
    def axis(a, b, fallback):
        c = np.cross(a, b)
        return unit(c) if np.linalg.norm(c) > 0.05 else unit(fallback)
    ax_s = axis(b0, bs, [0, 1, 0])
    ax_e = axis(h0, he, [0, 1, 0])
    ax_w = axis(h0, hw, [1, 0, 0])
    m = {"h0": h0.tolist(), "b0": b0.tolist(), "ax_s": ax_s.tolist(),
         "ax_e": ax_e.tolist(), "ax_w": ax_w.tolist()}
    # The hand also tilts when the upper arm moves: measure how much, to take it off.
    shoulder = angle_about(ax_s, b0, bs)
    m["couple"] = float(np.clip(angle_about(ax_e, h0, hs) / shoulder, -1.5, 1.5)) if abs(shoulder) > 5 else 1.0
    m["moved"] = {"shoulder": shoulder, "elbow": angle_about(ax_e, h0, he), "wrist": angle_about(ax_w, h0, hw)}
    return m


def user_angles(m, hand_g, bicep_g):
    """Shoulder, elbow and wrist angles (deg) of the user, relative to the start pose."""
    s = angle_about(m["ax_s"], m["b0"], unit(bicep_g))
    e = angle_about(m["ax_e"], m["h0"], unit(hand_g)) - m["couple"] * s
    w = angle_about(m["ax_w"], m["h0"], unit(hand_g))
    return {"shoulder_lift": s, "elbow_flex": e, "wrist_flex": w}


# ---- The arm -----------------------------------------------------------------------

def find_arm_port():
    from serial.tools import list_ports
    for p in list_ports.comports():
        if p.vid == 0x1A86:                    # the CH343 servo bus board
            return p.device
    sys.exit("No servo board (CH343) found. Is the arm's USB plugged in?")


class Arm:
    """The SO-101 servo bus, driven directly (no LeRobot robot class), so torque
    comes on gently: every goal starts at the joint's present position, and
    speed and acceleration are capped in the servos themselves."""

    SPEED = 700          # servo speed cap, steps/s (about 60 deg/s)
    ACCEL = 20           # servo acceleration (LeRobot uses 254, which snaps)

    def __init__(self, port):
        from lerobot.motors import Motor, MotorNormMode
        from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode

        motors = {n: Motor(i + 1, "sts3215", MotorNormMode.RANGE_0_100 if n == "gripper"
                           else MotorNormMode.DEGREES) for i, n in enumerate(ALL)}
        probe = FeetechMotorsBus(port=port, motors=motors)
        probe.connect()
        cal = probe.read_calibration()            # the arm's own calibration, from its servos
        probe.disconnect(disable_torque=False)
        os.makedirs(CAL_DIR, exist_ok=True)
        with open(os.path.join(CAL_DIR, ROBOT_ID + ".json"), "w") as f:
            json.dump({n: {"id": c.id, "drive_mode": c.drive_mode, "homing_offset": c.homing_offset,
                           "range_min": c.range_min, "range_max": c.range_max} for n, c in cal.items()}, f, indent=2)

        self.bus = FeetechMotorsBus(port=port, motors=motors, calibration=cal)
        self.bus.connect()
        raw = self.bus.sync_read("Present_Position", normalize=False)
        self.bus.disable_torque()
        for n, c in cal.items():
            self.bus.write("Operating_Mode", n, OperatingMode.POSITION.value)
            self.bus.write("Acceleration", n, self.ACCEL)
            self.bus.write("Goal_Velocity", n, self.SPEED)
            # Start from where the joint is (pulled inside its range if it rests outside).
            self.bus.write("Goal_Position", n, int(min(max(raw[n], c.range_min), c.range_max)), normalize=False)
            if n == "gripper":
                self.bus.write("Max_Torque_Limit", n, 500)     # as LeRobot: protect the gripper
                self.bus.write("Protection_Current", n, 250)
                self.bus.write("Overload_Torque", n, 25)
        self.bus.enable_torque()
        # Each joint's safe range in degrees (degrees mode: 0 is the middle of the range).
        self.limits = {n: (c.range_max - c.range_min) * 360 / 4095 / 2 - MARGIN_DEG for n, c in cal.items()}

    def read(self):
        return {n: float(v) for n, v in self.bus.sync_read("Present_Position").items()}

    def send(self, goals):
        self.bus.sync_write("Goal_Position", goals)

    def close(self):
        self.bus.disconnect(disable_torque=False)   # torque stays on: the arm holds its pose


# ---- Window and loop ---------------------------------------------------------------

class App:
    def __init__(self, root, reader, arm):
        self.root, self.reader, self.arm, self.limits = root, reader, arm, arm.limits
        self.channels = pinch.channel_names(reader)
        self.gestures = pinch.load_model(os.path.join(ROOT, pinch.MODEL_FILE), self.channels)
        self.motion = self.load_motion()
        self.running = False
        self.started = 0.0
        self.cal = None                         # (pose index, start time, samples) while calibrating
        start = arm.read()
        self.target = dict(start)               # where we ask the arm to go
        self.cmd = dict(start)                  # what we actually send (rate limited)
        self.neutral = {j: 0.0 for j in JOINTS} # the arm's pose for your start pose
        root.title("EMG Robot Arm")
        self.text = tk.Label(root, font=("Segoe UI", 16, "bold"), justify="left", anchor="w",
                             bg="#14141f", fg="white", height=4, wraplength=820)
        self.canvas = tk.Canvas(root, width=900, height=300, bg="#14141f", highlightthickness=0)
        self.done_msg = ""
        self.info = tk.Label(root, font=("Consolas", 12), justify="left", anchor="w",
                             bg="#14141f", fg="#9cf", width=78, height=12)
        self.text.pack(fill="x", padx=12, pady=(10, 0))
        self.canvas.pack()
        self.info.pack(fill="x", padx=12)
        root.configure(bg="#14141f")
        root.bind("<KeyPress>", self.on_key)
        root.protocol("WM_DELETE_WINDOW", self.quit)

    def load_motion(self):
        try:
            with open(MOTION_FILE) as f:
                m = json.load(f)
            m.setdefault("sign", {"shoulder_lift": 1, "elbow_flex": 1, "wrist_flex": 1, "gripper": 1})
            m.setdefault("gain", 1.0)
            return m
        except (OSError, ValueError):
            return None

    def save_motion(self):
        with open(MOTION_FILE, "w") as f:
            json.dump(self.motion, f, indent=2)

    def latest(self, names):
        data, _ = self.reader.snapshot()
        return [data[n][-1][1] if data.get(n) else 0.0 for n in names]

    def gesture(self):
        """'close', 'open' or None, forgivingly."""
        clench = self.latest(["clench"])[0] > 0.5
        if self.gestures and self.channels:
            now = time.monotonic() - self.reader.t0
            x = pinch.samples_between(self.reader, self.channels, now - pinch.SMOOTH / 100 - 0.05, now)[-pinch.SMOOTH:]
            if len(x):
                p, _ = pinch.probabilities(self.gestures, x.mean(0))
                if p.get("fist", 0) >= GRIP_PROB and p.get("fist", 0) > p.get("spread", 0):
                    return "close", f"FIST {p['fist']:.0%}"
                if p.get("spread", 0) >= GRIP_PROB:
                    return "open", f"SPREAD {p['spread']:.0%}"
                best = max(p, key=p.get)
                return ("close" if clench else None), f"{best} {p[best]:.0%}"
        return ("close" if clench else None), ("clench" if clench else "no gesture model: fist = clench only")

    def on_key(self, e):
        k = e.keysym
        if k == "Escape":
            self.quit()
        elif k == "space":
            self.running = not self.running
            self.started = time.monotonic()
            self.cmd.update(self.arm.read())
            self.target.update(self.cmd)
        elif k.lower() == "m":
            self.running = False
            self.cal = (0, time.monotonic(), [])
            self.done_msg = ""
        elif self.motion and k in "1234":
            j = (JOINTS + ["gripper"])[int(k) - 1]
            self.motion["sign"][j] *= -1
            self.save_motion()
        elif self.motion and k in ("plus", "equal", "minus"):
            self.motion["gain"] = float(np.clip(self.motion["gain"] * (1.25 if k != "minus" else 0.8), 0.3, 4))
            self.save_motion()

    def calibrate_step(self, hand_g, bicep_g):
        """Returns (headline, colour, pose drawing, progress 0..1)."""
        i, t0, samples = self.cal
        name, title, what, drawing = POSES[i]
        ready = FIRST_READY_S if i == 0 else READY_S
        t = time.monotonic() - t0
        n = f"POSE {i + 1} OF {len(POSES)}"
        if t < ready:
            head = (f"{n}: {title}\n{what}\nGET READY... moving in {ready - t:.0f} s", "#ffd84d",
                    (t / ready) * 0)
        elif t < ready + MOVE_S:
            head = (f"{n}: {title}\n{what}\nMOVE NOW into the pose  ({ready + MOVE_S - t:.0f} s)", "#ff9f40",
                    (t - ready) / MOVE_S)
        else:
            samples.append((hand_g, bicep_g))   # only the HOLD phase is recorded
            head = (f"{n}: {title}\n{what}\nHOLD STILL... recording  ({ready + MOVE_S + HOLD_S - t:.1f} s)",
                    "#5cff8a", (t - ready - MOVE_S) / HOLD_S)
        if t >= ready + MOVE_S + HOLD_S:
            self.poses = getattr(self, "poses", {}) if i else {}
            arr = np.array(samples) if samples else np.array([(hand_g, bicep_g)])
            self.poses[name] = (arr[:, 0].mean(0), arr[:, 1].mean(0))
            if i + 1 < len(POSES):
                self.cal = (i + 1, time.monotonic(), [])
            else:
                old = self.motion or {}
                self.motion = build_motion(self.poses)
                self.motion["sign"] = old.get("sign", {"shoulder_lift": 1, "elbow_flex": 1, "wrist_flex": 1, "gripper": 1})
                self.motion["gain"] = old.get("gain", 1.0)
                self.save_motion()
                self.cal = None
                mv = self.motion["moved"]
                self.done_msg = (f"Calibrated! Your moves measured: shoulder {abs(mv['shoulder']):.0f} deg, "
                                 f"elbow {abs(mv['elbow']):.0f} deg, hand twist {abs(mv['wrist']):.0f} deg.")
                print(self.done_msg)
        return head[0], head[1], drawing, head[2]

    def draw_pose(self, drawing, colour, progress, ghost=True):
        """Side view of the arm pose to copy: body on the left, facing right."""
        cv = self.canvas
        cv.delete("all")
        W, H = int(cv["width"]), int(cv["height"])
        sx, sy = 170, 70                            # shoulder
        cv.create_oval(sx - 28, sy - 70, sx + 28, sy - 14, outline="#666", width=3)    # head
        cv.create_line(sx, sy - 14, sx, sy + 170, fill="#666", width=6)                # body
        cv.create_text(sx - 60, sy + 180, text="you (side view)", fill="#777", font=("Segoe UI", 10))

        def arm(upper_deg, fore_deg, thumb_up, col, width):
            ua = np.radians(upper_deg)
            ex, ey = sx + 110 * np.sin(ua), sy + 110 * np.cos(ua)          # elbow
            fa = np.radians(fore_deg)
            hx, hy = ex + 110 * np.cos(fa), ey - 110 * np.sin(fa)          # wrist
            cv.create_line(sx, sy, ex, ey, fill=col, width=width, capstyle="round")
            cv.create_line(ex, ey, hx, hy, fill=col, width=width, capstyle="round")
            if thumb_up:                                                   # hand on its edge, thumb up
                cv.create_line(hx, hy, hx + 34 * np.cos(fa), hy - 34 * np.sin(fa), fill=col, width=width + 8)
                cv.create_line(hx + 6, hy - 6, hx + 6, hy - 30, fill=col, width=5)
            else:                                                          # flat hand, palm down
                cv.create_line(hx, hy, hx + 40 * np.cos(fa), hy - 40 * np.sin(fa), fill=col, width=4)
            return ex, ey, hx, hy

        if ghost and drawing != POSES[0][3]:
            arm(*POSES[0][3], "#3a3a55", 10)                               # start pose, faint
        ex, ey, hx, hy = arm(*drawing, colour, 12)
        if drawing[2]:
            cv.create_text(hx + 60, hy - 55, text="THUMB UP", fill=colour, font=("Segoe UI", 14, "bold"))
        else:
            cv.create_text(hx + 75, hy + 22, text="palm down", fill=colour, font=("Segoe UI", 11))
        cv.create_rectangle(20, H - 22, W - 20, H - 8, outline="#555")
        cv.create_rectangle(20, H - 22, 20 + (W - 40) * min(max(progress, 0), 1), H - 8, fill=colour, outline="")

    def step(self):
        hand_g = np.array(self.latest(["hgx", "hgy", "hgz"]))
        bicep_g = np.array(self.latest(["bgx", "bgy", "bgz"]))
        imu_ok = np.linalg.norm(hand_g) > 0.3 and np.linalg.norm(bicep_g) > 0.3
        grip, glabel = self.gesture()
        colour = "white"
        if self.cal:
            head, colour, drawing, progress = self.calibrate_step(hand_g, bicep_g)
            self.draw_pose(drawing, colour, progress)
        elif not self.motion:
            head = "Press M to start the motion calibration.\nFour poses, about 30 s. The screen shows each pose to copy."
            self.draw_pose(POSES[0][3], "#888", 0)
        elif not self.running:
            head = (self.done_msg + "\n" if self.done_msg else "") + \
                "PAUSED: the arm holds still.\nGet into the START POSE shown below, then press SPACE."
            colour = "#9cf"
            self.draw_pose(POSES[0][3], "#9cf", 0, ghost=False)
        else:
            head = "RUNNING: move your arm.  Fist closes the claw, spread opens it.\nSPACE pauses."
            colour = "#5cff8a"
            if not getattr(self, "_drawn_run", False):
                self.canvas.delete("all")

        angles = {}
        if self.motion and imu_ok:
            angles = user_angles(self.motion, hand_g, bicep_g)
            if self.running and not self.cal:
                for j in JOINTS:
                    want = self.neutral[j] + self.motion["sign"][j] * self.motion["gain"] * angles[j]
                    self.target[j] = float(np.clip(want, -self.limits[j], self.limits[j]))
        if self.running and grip and self.motion:
            step = GRIP_RATE / RATE_HZ * (1 if grip == "open" else -1) * self.motion["sign"]["gripper"]
            self.target["gripper"] = float(np.clip(self.target["gripper"] + step, 0, 100))

        if self.running:
            fast = MAX_DEG_S if time.monotonic() - self.started > 3 else START_DEG_S
            for j in JOINTS + ["gripper"]:
                smooth = self.cmd[j] + SMOOTH * (self.target[j] - self.cmd[j])
                lim = fast / RATE_HZ * (2 if j == "gripper" else 1)
                self.cmd[j] = self.cmd[j] + float(np.clip(smooth - self.cmd[j], -lim, lim))
            try:
                self.arm.send({j: self.cmd[j] for j in JOINTS + ["gripper"]})
            except Exception as ex:                # a bus hiccup: report and keep going
                head = f"Arm write failed ({ex}); still trying."

        lines = [f"IMUs: {'ok' if imu_ok else 'MISSING (check the IMU wires)'}    gesture: {glabel}"]
        if self.motion:
            sg = self.motion["sign"]
            lines.append(f"gain x{self.motion['gain']:.2f}   directions: 1 shoulder {sg['shoulder_lift']:+d}  "
                         f"2 elbow {sg['elbow_flex']:+d}  3 wrist {sg['wrist_flex']:+d}  4 gripper {sg['gripper']:+d}")
        for j in JOINTS:
            a = angles.get(j)
            lines.append(f"{j:<14} you {a:+6.0f} deg   arm {self.cmd[j]:+6.1f} deg   (limit +-{self.limits[j]:.0f})"
                         if a is not None else f"{j:<14} arm {self.cmd[j]:+6.1f} deg")
        lines.append(f"{'gripper':<14} {self.cmd['gripper']:5.0f} %")
        lines.append("")
        lines.append("Keys: M motion calibration   SPACE start/pause   1-4 flip a direction   + - gain   Esc quit")
        self.text.config(text=head, fg=colour)
        self.info.config(text="\n".join(lines))

    def loop(self):
        try:
            self.step()
        finally:
            if self.root:
                self.root.after(int(1000 / RATE_HZ), self.loop)

    def quit(self):
        root, self.root = self.root, None
        if root is None:
            return
        try:
            self.arm.close()
        except Exception:
            pass
        self.reader.close()
        root.destroy()


def main():
    ap = argparse.ArgumentParser(description="Drive an SO-ARM101 with the EMG band.")
    ap.add_argument("--band-port", help="the EMG band, for example COM11")
    ap.add_argument("--arm-port", help="the arm's servo board, for example COM14")
    args = ap.parse_args()

    reader = Reader(args.band_port or find_port())
    reader.start()
    deadline = time.monotonic() + 8
    while not pinch.channel_names(reader) and time.monotonic() < deadline:
        time.sleep(0.1)
    if "hgx" not in reader.snapshot()[0]:
        print("The band sends no gravity data: upload the clench firmware again (pio run -e clench -t upload).")
    arm = Arm(args.arm_port or find_arm_port())
    root = tk.Tk()
    app = App(root, reader, arm)
    app.loop()
    root.mainloop()


if __name__ == "__main__":
    main()
