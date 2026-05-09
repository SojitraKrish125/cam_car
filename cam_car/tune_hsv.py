"""
tune_hsv.py — HSV Colour Threshold Calibrator
──────────────────────────────────────────────
Run this on any machine with a display (or via VNC to the Pi):

    python tune_hsv.py                    # live from camera stream
    python tune_hsv.py --image frame.jpg  # from a saved frame

Drag the trackbars until only your floor tape is white in the Mask.
Press 's' to print final values → paste into config.py.
Press 'q' to quit.
"""

import argparse
import sys

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=None)
    args = ap.parse_args()

    import config

    cv2.namedWindow("Mask",     cv2.WINDOW_NORMAL)
    cv2.namedWindow("Original", cv2.WINDOW_NORMAL)

    defaults = {"H_lo":20,"S_lo":80,"V_lo":80,"H_hi":35,"S_hi":255,"V_hi":255}
    for k, v in defaults.items():
        cv2.createTrackbar(k, "Mask", v, 180 if k.startswith("H") else 255, lambda x: None)

    static = args.image is not None
    if static:
        base = cv2.imread(args.image)
        if base is None:
            print(f"Cannot read: {args.image}"); sys.exit(1)

    while True:
        if static:
            frame = base.copy()
        else:
            import urllib.request
            try:
                with urllib.request.urlopen(config.CAMERA_URL, timeout=5) as r:
                    buf = b""
                    while True:
                        buf += r.read(4096)
                        s = buf.find(b"\xff\xd8"); e = buf.find(b"\xff\xd9", s + 2)
                        if s != -1 and e != -1:
                            arr   = np.frombuffer(buf[s:e+2], dtype=np.uint8)
                            frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                            break
            except Exception as ex:
                print(f"Stream: {ex}"); cv2.waitKey(500); continue

        lo = np.array([cv2.getTrackbarPos(k, "Mask") for k in ("H_lo","S_lo","V_lo")])
        hi = np.array([cv2.getTrackbarPos(k, "Mask") for k in ("H_hi","S_hi","V_hi")])
        hsv  = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, lo, hi)
        overlay = frame.copy()
        overlay[mask == 0] = (overlay[mask == 0] * 0.3).astype(np.uint8)

        cv2.imshow("Mask",     mask)
        cv2.imshow("Original", overlay)
        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("s"):
            print("\n── Paste into config.py ──────────────────")
            print(f"PATH_HSV_LOWER = ({lo[0]}, {lo[1]}, {lo[2]})")
            print(f"PATH_HSV_UPPER = ({hi[0]}, {hi[1]}, {hi[2]})")
            print("───────────────────────────────────────────\n")

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
