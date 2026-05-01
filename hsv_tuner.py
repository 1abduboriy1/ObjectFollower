"""
hsv_tuner.py
------------
Standalone HSV range finder.

Run this FIRST to get the correct HSV bounds for your target color,
then paste them into object_follower.py.

Usage:
    python hsv_tuner.py                   # uses default camera (index 0)
    python hsv_tuner.py --camera 1        # use camera index 1
    python hsv_tuner.py --image test.jpg  # tune on a static image

Controls:
    q / ESC  — quit and print final HSV values to terminal
"""

import argparse
import sys
import cv2
import numpy as np


# ── Default HSV starting values (good for red-ish objects) ────────────
DEFAULTS = {
    "H_min": 0,   "H_max": 10,
    "S_min": 120, "S_max": 255,
    "V_min": 70,  "V_max": 255,
}

WINDOW_ORIG = "HSV Tuner — Original"
WINDOW_MASK = "HSV Tuner — Mask"
TRACKBAR_WIN = "HSV Tuner — Controls"


def nothing(_):
    pass


def build_trackbars(win: str):
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 400, 300)
    for name, val in DEFAULTS.items():
        limit = 179 if name.startswith("H") else 255
        cv2.createTrackbar(name, win, val, limit, nothing)


def read_trackbars(win: str) -> tuple:
    h_min = cv2.getTrackbarPos("H_min", win)
    h_max = cv2.getTrackbarPos("H_max", win)
    s_min = cv2.getTrackbarPos("S_min", win)
    s_max = cv2.getTrackbarPos("S_max", win)
    v_min = cv2.getTrackbarPos("V_min", win)
    v_max = cv2.getTrackbarPos("V_max", win)
    return (
        np.array([h_min, s_min, v_min], dtype=np.uint8),
        np.array([h_max, s_max, v_max], dtype=np.uint8),
    )


def print_result(lower, upper):
    print("\n" + "=" * 50)
    print("  Copy these values into object_follower.py:")
    print("=" * 50)
    print(f"  HSV_LOWER = np.array({lower.tolist()})")
    print(f"  HSV_UPPER = np.array({upper.tolist()})")
    print("=" * 50 + "\n")


def run_tuner(source):
    build_trackbars(TRACKBAR_WIN)
    cv2.namedWindow(WINDOW_ORIG, cv2.WINDOW_NORMAL)
    cv2.namedWindow(WINDOW_MASK, cv2.WINDOW_NORMAL)

    is_camera = isinstance(source, cv2.VideoCapture)

    lower, upper = read_trackbars(TRACKBAR_WIN)

    while True:
        if is_camera:
            ret, frame = source.read()
            if not ret:
                print("[ERROR] Camera read failed.")
                break
        else:
            frame = source.copy()

        lower, upper = read_trackbars(TRACKBAR_WIN)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # For hues that wrap (red wraps around 0/180) we can merge two masks.
        # Simple single-range mask — works for most colors:
        mask = cv2.inRange(hsv, lower, upper)

        # Morphological cleanup to reduce noise
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_DILATE, kernel)

        result = cv2.bitwise_and(frame, frame, mask=mask)

        # Overlay current range on frame
        info = (f"H:[{lower[0]},{upper[0]}]  "
                f"S:[{lower[1]},{upper[1]}]  "
                f"V:[{lower[2]},{upper[2]}]")
        cv2.putText(frame, info, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 255, 255), 2)

        cv2.imshow(WINDOW_ORIG, frame)
        cv2.imshow(WINDOW_MASK, result)

        key = cv2.waitKey(30) & 0xFF
        if key in (ord("q"), 27):
            break

    print_result(lower, upper)
    cv2.destroyAllWindows()
    if is_camera:
        source.release()


def main():
    parser = argparse.ArgumentParser(description="HSV Color Range Tuner")
    parser.add_argument("--camera", type=int, default=0,
                        help="Camera device index (default: 0)")
    parser.add_argument("--image", type=str, default=None,
                        help="Path to a static image instead of camera")
    args = parser.parse_args()

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            print(f"[ERROR] Cannot read image: {args.image}")
            sys.exit(1)
        run_tuner(frame)
    else:
        cap = cv2.VideoCapture(args.camera)
        if not cap.isOpened():
            print(f"[ERROR] Cannot open camera {args.camera}")
            sys.exit(1)
        run_tuner(cap)


if __name__ == "__main__":
    main()