# EMG Band starter pack

Test programs for the XIAO ESP32S3 (or S3 Plus) and a live plotter, so you can
see your MyoWare signals before writing any mouse code.

Full build guide: https://claude.ai/artifact/8JjhGmDET4ffH9L9gHUqig
(the "Start here" section walks through this pack with pictures).

| File | What it does |
|---|---|
| `platformio.ini` | Board settings: test_emg, test_imu, test_emg_uno and clench |
| `src/test_emg.cpp` | Streams the four MyoWare ENV voltages, 100 times a second |
| `src/test_imu.cpp` | Finds the GY-521 motion sensors and streams their turn rates |
| `src/clench.cpp` | Two MyoWares on D0 and D1: calibrates, then detects a fist clench (LED + serial) |
| `tools/plot.py` | Live plot of whatever the board sends; `--save run.csv` records it; press c to calibrate |
| `tools/pinch.py` | Pinch recognition: finds the best method for your sensors, shows live percentages |
| `tools/clench_stats.py` | Reads a `--save` CSV: rest, peak, clench count, suggested thresholds |

## Safety first

When the sensor is on your arm, the USB cable goes only to a laptop running on
battery or to a power bank. Never to anything plugged into the wall (a charging
laptop, a desktop PC, a USB wall adapter). The pads connect your skin to the
circuit, and the circuit's ground runs down the USB cable. On a power bank the
clench program still works: the LED shows each clench. This is a hackathon
project, not a medical device.

## 1. Wire the MyoWares

Solder a 3-pin header into each MyoWare's VIN, GND and ENV holes, pins on the
top side (away from your skin). Put the XIAO across the middle of the
breadboard, then:

| From | To |
|---|---|
| XIAO 3V3 | 3V3 rail (the breadboard's red + strip) |
| XIAO GND | GND rail (the blue - strip) |
| every MyoWare VIN | 3V3 rail |
| every MyoWare GND | GND rail |
| MyoWare 1 ENV (flexor, little-finger side) | D0 |
| MyoWare 2 ENV (flexor, thumb side) | D1 |
| MyoWare 3 ENV (extensor, middle) | D3 |
| MyoWare 4 ENV (extensor, thumb side) | D8 |

Leave D2 free (start-up pin). Use female-to-male jumpers: female end on the
MyoWare pin, male end in the breadboard.

## 2. Upload and plot

1. Install VS Code and its PlatformIO extension, then File > Open Folder > this folder.
   The first build downloads the ESP32 tools, which takes a few minutes.
2. **Unplug your laptop's charger.** The pads connect your skin to the circuit, and
   the circuit's ground runs down the USB cable.
3. Plug in the XIAO and upload `test_emg`: PlatformIO sidebar > test_emg > Upload,
   or `pio run -e test_emg -t upload`.
4. Run the plotter:

   ```
   pip install pyserial matplotlib
   python tools/plot.py
   ```

   The Arduino IDE's Serial Plotter (115200 baud) works too. Only one program can
   have the port open at a time.

With nothing on your arm, all four lines sit near 0 V.

## 3. One sensor on, then all four

1. Wipe the forearm with an alcohol wipe and let it dry.
2. Snap three pads onto MyoWare 1, peel them and press it onto the palm side of
   the forearm, towards the little finger, 3 to 6 cm below the elbow crease.
   MID pad on the muscle bulge, END pad pointing towards the wrist.
3. Make a fist. The board's ENV LED glows and the MyoWare1 line jumps.
4. Set the gain: a hard squeeze should peak near the green dashed line (about 2.5 V).
   If it flattens at the top, turn the knob anticlockwise a little; if it barely
   moves, clockwise. Small turns; most boards are fine as they come.
5. Repeat for the other three, then check the gestures:

| Gesture | Should rise | Should stay low |
|---|---|---|
| Fist | 1 and 2 | |
| Pinch (thumb to index) | 2 | 1, or at least well below 2 |
| Open hand wide | 3 and 4 | 1 and 2 |

Record a minute of each with `python tools/plot.py --save gestures.csv` so you
can tune the click thresholds later without the band on.

## 4. Clench detector (two sensors)

Two MyoWares, one gesture: make a fist and the board says so. Each sensor is
scaled 0 to 1 on its own, and the clench follows whichever is higher.

**Wiring:**

| | MyoWare 1 | MyoWare 2 |
|---|---|---|
| VIN | 3V3 | 3V3 |
| GND | GND | GND |
| ENV | D0 | D1 |

One sensor on the upper forearm (3 to 6 cm below the elbow), one on the lower
forearm, both on the palm side. Set each gain so a hard squeeze peaks near 2.5 V
(section 3, step 4).

**Build and upload** (laptop on battery, see Safety first):

```
pio run -e clench -t upload
```

Run it in the PlatformIO terminal inside VS Code (PlatformIO sidebar > Miscellaneous >
New Terminal), or install the command line with `pip install platformio`. Or use
PlatformIO sidebar > clench > Upload.

**Calibrate:**

1. Start the plotter: `python tools/plot.py`
2. Rest your arm on the desk, then click the plot window and press **c**.
3. `relax...` appears at the bottom of the window (and in the terminal). Keep the
   arm completely relaxed for 3 s.
4. `clench hard...` appears and the LED blinks. Squeeze a hard fist and hold it
   until the countdown ends (3 s).
5. You see `emg1 calibrated: rest 0.072 V, max 2.214 V` and the same for emg2. Done. The numbers live in RAM;
   press c again whenever the pads move or after a reset.

The board also calibrates by itself for 6 s after every power-up (handy on a power
bank). If nobody was ready, just press c.

**What good output looks like.** The terminal:

```
clench detector. Press c in the plot window to calibrate.
relax...
2 s left
1 s left
clench hard...
2 s left
1 s left
emg1 calibrated: rest 0.072 V, max 2.214 V
emg2 calibrated: rest 0.118 V, max 1.640 V
clench ON t=41230
clench OFF t=42010
```

The raw lines from the board (for example in a serial monitor) look like this,
100 a second:

```
emg1:0.071,emg2:0.118,level1:0.00,level2:0.00,clench:0,top:3.10      relaxed
emg1:1.912,emg2:1.420,level1:0.86,level2:0.85,clench:1,top:3.10      fist
```

The plot shows five strips:

- **emg1, emg2**: the voltages. It sits near 0.05 to 0.15 V relaxed and jumps to 1.5 to 2.5 V
  on a fist.
- **level1, level2**: the same signals on a 0 to 1 scale. It stays under about 0.1 relaxed and
  rises above 0.5 on a firm fist.
- **clench**: steps to "on" a moment after you squeeze and back to "off" when you let go.

The XIAO's user LED (GPIO21) lights while the fist is held. A light squeeze or a wrist
flick should not turn it on. If it flickers, see below.

**Tune offline.** Record some clenches of different strengths (calibrate first):

```
python tools/plot.py --save clench.csv
python tools/clench_stats.py clench.csv
```

It prints the rest level, the peak level, how many clenches it found, how many
the board saw, and ON/OFF thresholds to try. Put those into `ON_LEVEL` and
`OFF_LEVEL` at the top of `src/clench.cpp` and upload again.

| Problem | Fix |
|---|---|
| `emg2 calibration failed: clench only 0.20 V above rest` | Press the pads down, check ENV is on D0 or D1, turn the gain up a little, press c |
| `max is at the top of the range` | Turn the gain knob down a little, press c |
| Clench never turns on | Squeeze harder or for longer (it needs 80 ms above 0.40), or try the stats script |
| Clench flickers or turns on when relaxed | Recalibrate fully relaxed; check for a lifted pad or a charger plugged in |

## 5. Pinch gestures (which finger)

Three MyoWares: MyoWare 1 and 2 on the finger flexors (palm side, ENV to D0 and
D1) and MyoWare 3 on the extensors (back of the forearm, ENV to D3). With the
clench program on the board, `tools/pinch.py` tells thumb-to-index, middle and
ring pinches apart and shows how likely each one is.

```
python tools/pinch.py
```

Or double-click `Open Sensor Windows.bat` in this folder.

Close plot.py first (only one program can have the port); pinch.py opens the same
line graphs in a second window. Then click the pinch window,
press **g** and follow the big prompts (about 80 s): relax, then thumb to index,
middle and ring, a fist and a wide spread, each held for 3 s, three times
through. Do each one firmly and the same way each time. The fist and spread are
gestures of their own and also set each sensor's 100% mark, so the pinches are
measured against your real maximum.
Got one wrong? Press **g** again to start over, or **Esc** to cancel and keep
the previous calibration.

After calibrating it tries ten methods on your data (four ways of reading the
sensors times three kinds of classifier) and keeps whichever does best on a round
it did not learn from. The terminal lists them all. The window shows:

- **Bars**: rest, index, middle, ring, fist and spread as percentages that add up to 100.
- **Calibration quality**: how often the best method was right on a round it had
  not learned from (guessing gets 17%). 85% or more is good; under 60% means the
  percentages are rough. It also names the pair it mixes up most.
- **Method and sensor value**: which method won, and how many points each sensor
  adds (the quality with that sensor left out). Use it to place electrodes.
- **Clouds**: each gesture's readings in the 2D view that separates them best,
  with a black dot for right now. Overlapping clouds are hard to tell apart.

Calibration always produces a result, even a poor one, and saves it to
`pinch_model.json` (the raw readings go to `pinch_data.json`). Recalibrate after
moving the pads. `python tools/pinch.py --analyze` re-runs the method search on
the last calibration without the board.

## 6. Shake detection (two motion sensors)

Two GY-521 (MPU-6050) boards share the I2C bus: VCC to 3V3, GND to GND, SDA to
D4, SCL to D5, INT unconnected.

| Sensor | Where | AD0 | Address |
|---|---|---|---|
| hand | back of the hand | unconnected | 0x68 |
| bicep | upper arm | bridged to its VCC | 0x69 |

The clench program reads both 100 times a second. Each gets a shake score
(`hand` and `bicep` in plot.py): fast movement only, with gravity and slow arm
movement removed. `shake` turns on when the hand shakes **and the upper arm does
not**: the rule is `hand - K x bicep` above a threshold for 150 ms, so shaking the
whole arm cancels out. Shake stays off while either IMU is missing.

**Calibrate shaking** (about 12 s): press **s** in plot.py or pinch.py, then
follow the prompts: keep the whole arm still (4 s), shake only your hand with a
loose wrist (4 s, LED blinks), then shake the whole arm from the shoulder (4 s).
It measures K and the ON/OFF thresholds, saves them in the board's flash (they
survive power-off), and reports, for example:

```
shake calibrated (good): catches 92% of hand shaking, ignores 97% of arm shaking and 100% of keeping still
```

It always saves something; if it says "poor", press s and do it again. The terminal shows `hand IMU (0x68): found` at start-up and
`shake ON` / `shake OFF` as it changes. If `hand` reacts when you move your
upper arm, the two addresses are swapped: swap `HAND_ADDR` and `BICEP_ADDR` in
`src/clench.cpp`.

`test_imu` still works as a plain wiring check.

## 7. Demo game

Gesture Blaster: targets labelled FIST, SPREAD, INDEX, MIDDLE or RING drift
down the screen. Hold the matching gesture briefly to blast the lowest one of
that kind (+10); keep holding to blast the next. It is forgiving: a gesture that
only somewhat looks like a target on screen still counts. And when a target gets
near the bottom, any gesture at all saves it. Shake your hand for a
bomb that clears the screen (then it recharges for 4 s). A target that reaches
the red line costs a life; after 6 the game is over: press R or make a fist to restart. The bar at the bottom shows
the gesture the band sees right now and how sure it is.

1. Calibrate the gestures first: `python tools/pinch.py`, press g, follow the prompts.
2. Close pinch.py and plot.py (only one program can use the serial port).
3. Double-click `Play EMG Game.bat` (or run `python tools/game.py`). Esc quits.

Without a calibration (`pinch_model.json`) the game still runs, using only the
board's clench (as FIST) and shake. No board, or want to try it without one?
`python tools/game.py --keyboard`: keys 1 to 5 are index, middle, ring, fist and
spread, space is the shake bomb. It switches to keyboard mode by itself if no
board is found or the port is busy. Pinches are hard to tell apart, so FIST and
SPREAD targets come more often; change `TARGET_MIX` at the top of
`tools/game.py` to change the mix.

## If something's wrong

| What you see | Fix |
|---|---|
| Upload fails | Hold BOOT while plugging in USB, then upload again |
| plot.py can't open the port | Close other serial monitors; pass `--port` |
| A line stays at 0 V while you squeeze | Check that sensor's VIN and GND wires; press the pads down |
| A line sits high while you relax | A pad has lifted, or the gain is too high |
| Steady fuzz on every line | Laptop charger plugged in, or loose pads |
| `nothing answered` in test_imu | Check VCC, GND, SDA (D4) and SCL (D5) |
