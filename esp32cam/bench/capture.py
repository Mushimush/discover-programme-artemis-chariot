#!/usr/bin/env python3
"""Collect photos straight from the ESP32-CAM's /stream, for training and for replay.py.

    python3 capture.py --ip 192.168.1.50 --out photos/object      # object in view
    python3 capture.py --ip 192.168.1.50 --out photos/no_object   # object NOT in view

Saves the camera's own 320x240 JPEGs (exactly what the rover sees), at most one
every --every seconds, and skips frames almost identical to the last one saved,
so leaving the camera still does not fill the folder with copies. Move the
camera or the object while it runs: change distance, angle, position in the
frame, lighting and room.

A preview window shows the count. Keys: SPACE pause/resume, Q quit.
Use the same photos to train in Edge Impulse; replay.py scores the result.
Needs: pip install opencv-python numpy
"""
import argparse, os, time, urllib.request
import cv2
import numpy as np


def frames(url):
    """Yield raw JPEG bytes from an MJPEG stream."""
    stream = urllib.request.urlopen(url, timeout=10)
    buf = b""
    while True:
        chunk = stream.read(4096)
        if not chunk:
            return
        buf += chunk
        start = buf.find(b"\xff\xd8")
        end = buf.find(b"\xff\xd9", start + 2)
        if start != -1 and end != -1:
            yield buf[start:end + 2]
            buf = buf[end + 2:]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", required=True, help="ESP32-CAM address (shown in the serial monitor)")
    ap.add_argument("--out", required=True, help="folder to save into (created if missing)")
    ap.add_argument("--count", type=int, default=300, help="stop after this many saved photos")
    ap.add_argument("--every", type=float, default=0.5, help="minimum seconds between saves")
    ap.add_argument("--min-change", type=float, default=4.0,
                    help="skip a frame if its mean pixel difference from the last save is below this")
    ap.add_argument("--no-preview", action="store_true")
    a = ap.parse_args()

    os.makedirs(a.out, exist_ok=True)
    existing = len([f for f in os.listdir(a.out) if f.endswith(".jpg")])
    prefix = os.path.basename(os.path.normpath(a.out))
    saved, last_t, last_small, paused = 0, 0.0, None, False
    print(f"Saving to {a.out} ({existing} already there). SPACE pause, Q quit.")

    for jpg in frames(f"http://{a.ip}/stream"):
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        now = time.time()
        small = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (80, 60)).astype(np.int16)
        changed = last_small is None or np.abs(small - last_small).mean() >= a.min_change
        if not paused and now - last_t >= a.every and changed and img.shape[:2] == (240, 320):
            name = f"{prefix}_{int(now * 1000)}.jpg"
            with open(os.path.join(a.out, name), "wb") as f:
                f.write(jpg)               # original bytes, no re-encoding
            saved += 1
            last_t, last_small = now, small
            print(f"\r{saved}/{a.count} saved", end="", flush=True)
        if not a.no_preview:
            view = cv2.resize(img, (640, 480))
            label = "PAUSED" if paused else f"{saved}/{a.count}"
            cv2.putText(view, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            cv2.imshow("capture", view)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                paused = not paused
        if saved >= a.count:
            break
    print(f"\nDone: {saved} new photos in {a.out}")


if __name__ == "__main__":
    main()
