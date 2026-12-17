#!/usr/bin/env python3
"""Hand-moved capture: the camera stays still, a person moves the rocket.

    python3 auto/hand_session.py --distance 0.3 --seconds 60 --note "slide left/right, rotate"
    python3 auto/hand_session.py --distance 0 --seconds 60 --note "no rocket, point camera around"

Takes a photo about every --every seconds for --seconds, skipping frames that are
almost identical to the last one saved. Writes data/sessions/<id>/ with the JPEGs,
meta.jsonl and session.json, the same layout as capture_session.py, so labelling
treats both alike. The rover is stopped and the camera stays paused throughout.
"""
import argparse, datetime, json, os, sys, time
import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from devices import Camera, Rover  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SESSIONS = os.path.join(ROOT, "data", "sessions")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--distance", type=float, required=True, help="rocket distance in metres; 0 = no rocket")
    ap.add_argument("--seconds", type=float, default=60)
    ap.add_argument("--every", type=float, default=0.5)
    ap.add_argument("--min-change", type=float, default=1.5, help="mean abs grey difference to count as new")
    ap.add_argument("--note", default="")
    a = ap.parse_args()

    cam = Camera()
    cam.pause(True)
    try:
        Rover().stop()
    except Exception:
        pass  # rover may be off while charging; the camera is all we need
    sid = datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + f"_hand_d{a.distance:g}"
    out = os.path.join(SESSIONS, sid)
    os.makedirs(out)
    json.dump({"session": sid, "kind": "hand", "distance_m": a.distance, "note": a.note},
              open(os.path.join(out, "session.json"), "w"), indent=1)
    meta = open(os.path.join(out, "meta.jsonl"), "w")
    print(f"session {sid}: {a.seconds:.0f} s, camera {cam.ip}", flush=True)
    t0, last, n, skipped = time.time(), None, 0, 0
    while time.time() - t0 < a.seconds:
        t = time.time()
        try:
            jpg, up = cam.capture()
        except Exception as e:
            print(f"  capture failed: {e}", flush=True)
            time.sleep(0.5)
            continue
        g = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
        if g is None:
            continue
        small = cv2.resize(g, (80, 60)).astype(np.int16)
        if last is not None and np.abs(small - last).mean() < a.min_change:
            skipped += 1
        else:
            name = f"{sid}_{n:04d}.jpg"
            open(os.path.join(out, name), "wb").write(jpg)
            meta.write(json.dumps({"file": name, "t": round(t - t0, 2), "uptime_ms": up,
                                   "distance_m": a.distance}) + "\n")
            meta.flush()
            last, n = small, n + 1
            if n % 10 == 0:
                print(f"  {time.time() - t0:4.0f}s  {n} photos", flush=True)
        time.sleep(max(0, a.every - (time.time() - t)))
    print(f"saved {n} photos ({skipped} near-duplicates skipped) to {out}")


if __name__ == "__main__":
    main()
