"""
object_follower.py
------------------
ObjectFollower v1.0 — Pan-Tilt Servo Control Loop (vision half)

What it does:
  1. Reads live camera frames.
  2. Converts each frame to HSV and applies a color mask.
  3. Finds the largest contour above MIN_CONTOUR_AREA.
  4. Computes the centroid and its (dx, dy) pixel offset from frame center.
  5. Runs two PID controllers (pan-axis x, tilt-axis y).
  6. Displays the P-controller output — ready to drive a real servo in v2.0.

How to tune:
  ① Run hsv_tuner.py to get HSV_LOWER / HSV_UPPER for your object.
  ② Paste those values below.
  ③ Adjust KP_X / KP_Y so the output value tracks smoothly without
     oscillating (start low, e.g. 0.05, increase until responsive).
  ④ v2.0: uncomment Ki/Kd in pid_controller.py and tune.

Key bindings (while running):
  q / ESC  — quit
  r        — reset PID integrators
  s        — save current frame as snapshot.jpg
  +/-      — increase/decrease Kp on both axes by 0.01
"""

import sys
import time
import cv2
import numpy as np

from pid_controller import PIDController


# ══════════════════════════════════════════════════════════════════════
#  ①  PASTE YOUR HSV VALUES HERE  (run hsv_tuner.py first)
# ══════════════════════════════════════════════════════════════════════
#  Default = orange/yellow ball in typical indoor lighting.
#  Red wraps in HSV (0–10 AND 170–180).  For red, keep two masks
#  and OR them together — see the red-handling block in process_frame().
HSV_LOWER = np.array([100, 145, 70])
HSV_UPPER = np.array([100, 102, 204])

# ══════════════════════════════════════════════════════════════════════
#  ②  PID GAINS  (P only for v1.0 — tune Ki/Kd in pid_controller.py)
# ══════════════════════════════════════════════════════════════════════
KP_X = 0.08   # pan   (left-right)   gain — output per pixel of error
KP_Y = 0.08   # tilt  (up-down)      gain — output per pixel of error
KI   = 0.00   # integral gain (set in pid_controller.py)
KD   = 0.00   # derivative gain (set in pid_controller.py)

# ══════════════════════════════════════════════════════════════════════
#  ③  OTHER SETTINGS
# ══════════════════════════════════════════════════════════════════════
CAMERA_INDEX   = 0       # change if you have multiple cameras
MIN_CONTOUR_AREA = 800   # px² — ignore tiny blobs / noise
FRAME_WIDTH    = 640
FRAME_HEIGHT   = 480
SHOW_MASK      = True    # set False to hide the mask preview window

# Morphological kernel for noise cleanup
_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))


# ──────────────────────────────────────────────────────────────────────
def build_mask(hsv_frame: np.ndarray) -> np.ndarray:
    """
    Apply HSV threshold and clean up the mask.

    For RED objects (hue wraps around 0/180):
        Uncomment the two-mask section below.
    """
    mask = cv2.inRange(hsv_frame, HSV_LOWER, HSV_UPPER)

    # ── RED-HUE WRAP-AROUND (uncomment for red objects) ───────────────
    # mask1 = cv2.inRange(hsv_frame, np.array([0,  100, 100]),
    #                                np.array([10, 255, 255]))
    # mask2 = cv2.inRange(hsv_frame, np.array([170, 100, 100]),
    #                                np.array([180, 255, 255]))
    # mask = cv2.bitwise_or(mask1, mask2)
    # ──────────────────────────────────────────────────────────────────

    # Erode then dilate (open) removes small speckles
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,   _KERNEL)
    # Dilate to fill holes inside the object
    mask = cv2.morphologyEx(mask, cv2.MORPH_DILATE, _KERNEL)
    return mask


# ──────────────────────────────────────────────────────────────────────
def find_largest_contour(mask: np.ndarray):
    """
    Return the single largest contour above MIN_CONTOUR_AREA,
    or None if nothing qualifies.
    """
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    if not contours:
        return None
    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < MIN_CONTOUR_AREA:
        return None
    return largest


# ──────────────────────────────────────────────────────────────────────
def centroid(contour) -> tuple[int, int]:
    """Return (cx, cy) pixel coordinates of a contour's centroid."""
    M = cv2.moments(contour)
    if M["m00"] == 0:
        return (0, 0)
    cx = int(M["m10"] / M["m00"])
    cy = int(M["m01"] / M["m00"])
    return cx, cy


# ──────────────────────────────────────────────────────────────────────
def draw_hud(
    frame: np.ndarray,
    cx: int, cy: int,
    dx: int, dy: int,
    out_x: float, out_y: float,
    kp: float,
    lost: bool,
    fps: float,
):
    """Render the on-screen HUD overlay."""
    h, w = frame.shape[:2]
    fc_x, fc_y = w // 2, h // 2

    # Cross-hair at frame center
    cv2.line(frame, (fc_x - 20, fc_y), (fc_x + 20, fc_y), (200, 200, 200), 1)
    cv2.line(frame, (fc_x, fc_y - 20), (fc_x, fc_y + 20), (200, 200, 200), 1)

    if not lost:
        # Bounding cross on centroid
        cv2.drawMarker(frame, (cx, cy), (0, 255, 0),
                       cv2.MARKER_CROSS, 20, 2)
        cv2.circle(frame, (cx, cy), 8, (0, 255, 0), 2)

        # Error arrow from frame center to centroid
        cv2.arrowedLine(frame, (fc_x, fc_y), (cx, cy),
                        (0, 200, 255), 2, tipLength=0.15)

        # Error bar — horizontal (pan)
        bar_y = h - 30
        bar_len = int(min(abs(dx) / (w / 2) * (w // 2 - 20), w // 2 - 20))
        bar_col = (0, 140, 255)
        if dx >= 0:
            cv2.rectangle(frame, (fc_x, bar_y - 6),
                          (fc_x + bar_len, bar_y + 6), bar_col, -1)
        else:
            cv2.rectangle(frame, (fc_x - bar_len, bar_y - 6),
                          (fc_x, bar_y + 6), bar_col, -1)
        cv2.rectangle(frame, (20, bar_y - 6), (w - 20, bar_y + 6),
                      (80, 80, 80), 1)

    # ── Text HUD ──────────────────────────────────────────────────────
    status = "TRACKING" if not lost else "SEARCHING..."
    color  = (0, 255, 80) if not lost else (0, 60, 255)

    lines = [
        (f"Status : {status}", color),
        (f"FPS    : {fps:.1f}", (220, 220, 220)),
    ]
    if not lost:
        lines += [
            (f"Centroid: ({cx}, {cy}) px", (200, 200, 200)),
            (f"Error X : {dx:+d} px  ->  Pan  out: {out_x:+.4f}", (0, 220, 255)),
            (f"Error Y : {dy:+d} px  ->  Tilt out: {out_y:+.4f}", (0, 220, 255)),
            (f"Kp      : {kp:.3f}   [+/-] to tune", (180, 180, 180)),
        ]

    for i, (text, col) in enumerate(lines):
        cv2.putText(frame, text, (10, 28 + i * 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.62, col, 2)

    # Corner watermark
    cv2.putText(frame, "ObjectFollower v1.0", (w - 210, h - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (100, 100, 100), 1)


# ──────────────────────────────────────────────────────────────────────
def main():
    cap = cv2.VideoCapture(CAMERA_INDEX)
    if not cap.isOpened():
        print(f"[ERROR] Cannot open camera {CAMERA_INDEX}")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fc_x, fc_y = actual_w // 2, actual_h // 2

    print(f"[INFO] Camera opened: {actual_w}×{actual_h}")
    print(f"[INFO] Frame center: ({fc_x}, {fc_y})")
    print(f"[INFO] HSV range  lower={HSV_LOWER.tolist()}  upper={HSV_UPPER.tolist()}")
    print("[INFO] Controls: q/ESC=quit  r=reset PID  s=screenshot  +/-=Kp")

    pid_x = PIDController(kp=KP_X, ki=KI, kd=KD, output_limits=(-1.0, 1.0))
    pid_y = PIDController(kp=KP_Y, ki=KI, kd=KD, output_limits=(-1.0, 1.0))

    cv2.namedWindow("ObjectFollower", cv2.WINDOW_NORMAL)
    if SHOW_MASK:
        cv2.namedWindow("Mask", cv2.WINDOW_NORMAL)

    fps_counter = 0
    fps_timer   = time.monotonic()
    fps         = 0.0
    kp_current  = KP_X   # shared display value — adjust both axes together

    while True:
        ret, frame = cap.read()
        if not ret:
            print("[ERROR] Frame capture failed.")
            break

        # ── FPS bookkeeping ───────────────────────────────────────────
        fps_counter += 1
        now = time.monotonic()
        if now - fps_timer >= 0.5:
            fps = fps_counter / (now - fps_timer)
            fps_counter = 0
            fps_timer   = now

        # ── Vision pipeline ───────────────────────────────────────────
        hsv  = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = build_mask(hsv)

        if SHOW_MASK:
            cv2.imshow("Mask", mask)

        contour = find_largest_contour(mask)
        lost = contour is None

        dx = dy = 0
        out_x = out_y = 0.0

        if not lost:
            cx, cy = centroid(contour)

            # Pixel offset from frame center
            # +dx = object is to the RIGHT  → servo must pan RIGHT
            # +dy = object is BELOW center  → servo must tilt DOWN
            dx = cx - fc_x
            dy = cy - fc_y

            # P-controller output (this IS the servo command in v2.0)
            out_x = pid_x.update(float(dx))
            out_y = pid_y.update(float(dy))

            # Print to terminal every frame (pipe this to your servo driver)
            print(
                f"\r  dx={dx:+5d}px  dy={dy:+5d}px  "
                f"pan={out_x:+.4f}  tilt={out_y:+.4f}   ",
                end="",
                flush=True,
            )

            # Draw contour outline
            cv2.drawContours(frame, [contour], -1, (0, 255, 0), 2)
        else:
            pid_x.reset()
            pid_y.reset()
            cx = cy = 0

        # ── HUD ───────────────────────────────────────────────────────
        draw_hud(frame, cx, cy, dx, dy, out_x, out_y,
                 kp_current, lost, fps)
        cv2.imshow("ObjectFollower", frame)

        # ── Key handling ──────────────────────────────────────────────
        key = cv2.waitKey(1) & 0xFF

        if key in (ord("q"), 27):            # quit
            break
        elif key == ord("r"):                # reset PID
            pid_x.reset()
            pid_y.reset()
            print("\n[INFO] PID reset.")
        elif key == ord("s"):                # screenshot
            fname = f"snapshot_{int(time.time())}.jpg"
            cv2.imwrite(fname, frame)
            print(f"\n[INFO] Saved {fname}")
        elif key == ord("+") or key == ord("="):
            kp_current = round(kp_current + 0.01, 4)
            pid_x.kp = pid_y.kp = kp_current
            print(f"\n[INFO] Kp → {kp_current:.4f}")
        elif key == ord("-"):
            kp_current = max(0.0, round(kp_current - 0.01, 4))
            pid_x.kp = pid_y.kp = kp_current
            print(f"\n[INFO] Kp → {kp_current:.4f}")

    print()
    cap.release()
    cv2.destroyAllWindows()
    print("[INFO] ObjectFollower stopped.")


if __name__ == "__main__":
    main()