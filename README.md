# ObjectFollower v1.0
> Color-tracking vision loop — the P-term of a pan-tilt servo PID controller.

```
Camera → HSV mask → largest contour → centroid → (dx, dy) error → PID output
```

---

## What it ships today

| ✅ | Feature |
|----|---------|
| ✅ | Live camera feed tracks a colored object |
| ✅ | `(dx, dy)` pixel offset from frame center shown every frame |
| ✅ | Offset changes visibly as the object moves |
| ✅ | P-controller output printed and overlaid (`pan=`, `tilt=`) |
| ✅ | HSV color picker (`hsv_tuner.py`) — no guessing |
| ✅ | I and D term stubs in `pid_controller.py` — ready to tune |

---

## Files

```
object_follower.py   ← main tracking loop (start here)
pid_controller.py    ← discrete PID class (tune gains here)
hsv_tuner.py         ← interactive HSV range picker (run this first)
README.md            ← you are here
```

---

## Quick start

### 1 — Install dependencies
```bash
pip install opencv-python numpy
```

### 2 — Find your HSV range
```bash
python hsv_tuner.py
```
Drag sliders until only your object is visible in the mask window.  
Press **q** — the terminal prints the exact values to paste into `object_follower.py`.

### 3 — Paste HSV values
Open `object_follower.py` and update these two lines:
```python
HSV_LOWER = np.array([H_min, S_min, V_min])
HSV_UPPER = np.array([H_max, S_max, V_max])
```

### 4 — Run the tracker
```bash
python object_follower.py
```

---

## Understanding the output

```
dx=+87px  dy=-34px  pan=+0.0070  tilt=-0.0027
```

| Field | Meaning |
|-------|---------|
| `dx`  | Pixels right of center (+) or left (-) |
| `dy`  | Pixels below center (+) or above (-) |
| `pan` | P-controller output for the pan servo (−1 … +1) |
| `tilt`| P-controller output for the tilt servo (−1 … +1) |

The `pan` / `tilt` values **are** what a servo driver consumes in v2.0.

---

## Tuning guide

### Step 1 — Tune Kp (do this in v1.0)

Located in `object_follower.py`:
```python
KP_X = 0.08   # pan axis gain
KP_Y = 0.08   # tilt axis gain
```

Or press **+** / **−** while running to adjust live.

| Symptom | Fix |
|---------|-----|
| Output barely moves | Increase Kp |
| Output oscillates / overshoots | Decrease Kp |
| Object lost but output still high | Check `reset()` is called on lost |

### Step 2 — Add Ki (remove steady-state error)

In `pid_controller.py`, uncomment:
```python
self._integral += error * dt
self._integral = max(-self._integral_limit,
                     min(self._integral_limit, self._integral))
```
Then set `KI = 0.002` in `object_follower.py` and increase slowly.

> **Anti-windup** is already implemented — the integral is clamped to `±output_range/2`.

### Step 3 — Add Kd (damp overshoot)

In `pid_controller.py`, uncomment:
```python
derivative = (error - self._prev_error) / dt
```
Then set `KD = 0.001` and increase slowly.

---

## Common fixes

| Problem | Cause | Fix |
|---------|-------|-----|
| Mask picks up background | HSV range too wide | Re-run `hsv_tuner.py`, narrow S/V range |
| Centroid jumps wildly | Multiple small blobs | Increase `MIN_CONTOUR_AREA` (default 800 px²) |
| Nothing detected | Lighting too dim or bright | Adjust V_min/V_max in tuner |
| Centroid follows wrong object | Multiple objects | Works by design — keeps largest contour only |
| Red object not tracked | Red wraps in HSV (0 and 180) | Uncomment the two-mask block in `build_mask()` |
| Camera index wrong | Multiple cameras | Set `CAMERA_INDEX = 1` (or 2…) |

---

## Key bindings

| Key | Action |
|-----|--------|
| `q` / `ESC` | Quit |
| `r` | Reset PID integrators |
| `s` | Save screenshot |
| `+` / `-` | Increase / decrease Kp by 0.01 |

---

## v2.0 bridge

The `pan` / `tilt` values are already in `[−1, +1]` — the servo driver range.  
In v2.0 you will:

1. Map the output to PWM pulse width (e.g. 1000–2000 µs).
2. Send via `RPi.GPIO.PWM` or `adafruit_servokit`.
3. The control loop you built today drives the hardware unchanged.

```python
# v2.0 addition (example, Raspberry Pi + Adafruit ServoKit)
from adafruit_servokit import ServoKit
kit = ServoKit(channels=16)

# Inside the tracking loop:
pan_angle  = 90 + out_x * 90   # 0–180°
tilt_angle = 90 + out_y * 90
kit.servo[0].angle = pan_angle
kit.servo[1].angle = tilt_angle
```

---

## Architecture

```
┌─────────────┐    BGR     ┌──────────┐   HSV      ┌──────────┐
│   Camera    │ ─────────▶ │ Preproc  │ ────────▶ │ HSV Mask │
└─────────────┘            └──────────┘            └────┬─────┘
                                                        │ mask
                                                        ▼
┌─────────────┐  (dx,dy)  ┌──────────┐  contour  ┌──────────┐
│  PID(x, y)  │ ◀────────| Centroid │ ◀──────── │ Contours │
└──────┬──────┘           └──────────┘           └──────────┘
       │ pan, tilt
       ▼
┌─────────────────────────┐
│  HUD / terminal output  │  ──▶  v2.0: servo driver
└─────────────────────────┘
```