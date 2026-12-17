#!/usr/bin/env python3
"""Rotation-only capture session: the rover spins on the spot in small steps and
the ESP32-CAM takes photos at each step. Nothing drives forward.

    python3 auto/capture_session.py calibrate                 # measure turn per pulse
    python3 auto/capture_session.py run --distance 1.0 --note "living room, day"
    python3 auto/capture_session.py run --distance 0 --note "no rocket"   # negatives only

Each run writes data/sessions/<id>/ with the JPEGs and meta.jsonl (one line per
photo: step, shots, camera uptime, distance, measured image shift from the last
step). The rocket is in view for only some of the steps; labelling (step 3)
decides which photos contain it, so the out-of-view steps become negatives.

The turn is checked with the camera itself: phase correlation between steps gives
the horizontal shift in pixels. A step whose shift is ~0 means the rover did not
turn (stalled wheel, low battery); the run stops after 3 such steps in a row.
Camera stays paused and the rover is stopped on exit, including Ctrl-C.
"""
import argparse, datetime, json, os, sys, time
import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from devices import safe_session  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SESSIONS = os.path.join(ROOT, "data", "sessions")
HFOV_DEG = 66.0          # OV2640 stock lens, approx.
PX_PER_DEG = 320 / HFOV_DEG


def gray(jpg):
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
    return img.astype(np.float32) if img is not None else None


def shift_px(a, b):
    """Horizontal shift between two frames (pixels), and a confidence 0..1."""
    win = cv2.createHanningWindow(a.shape[::-1], cv2.CV_32F)
    (dx, dy), resp = cv2.phaseCorrelate(a, b, win)
    return dx, resp


def settle_capture(cam, settle):
    time.sleep(settle)
    cam.capture()                 # drop one frame: may be exposed mid-turn
    return cam.capture()


def calibrate(a):
    with safe_session() as (cam, rov):
        print(f"camera {cam.ip}, rover {rov.ip}")
        prev = gray(settle_capture(cam, 0.3)[0])
        for pulses in a.pulses:
            rov.turn(a.direction, pulses)
            jpg, _ = settle_capture(cam, a.settle)
            cur = gray(jpg)
            dx, conf = shift_px(prev, cur)
            print(f"{pulses} pulse(s): shift {dx:+6.1f}px  ~{abs(dx) / PX_PER_DEG:4.1f} deg "
                  f"({abs(dx) / PX_PER_DEG / pulses:.1f} deg/pulse)  confidence {conf:.2f}")
            prev = cur


def run(a):
    sid = datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + f"_d{a.distance:g}"
    out = os.path.join(SESSIONS, sid)
    os.makedirs(out)
    meta = open(os.path.join(out, "meta.jsonl"), "w")
    json.dump({"session": sid, "distance_m": a.distance, "note": a.note, "steps": a.steps,
               "pulses": a.pulses, "direction": a.direction}, open(os.path.join(out, "session.json"), "w"), indent=1)
    stalls, total_deg, n = 0, 0.0, 0
    with safe_session() as (cam, rov):
        print(f"session {sid}: camera {cam.ip}, rover {rov.ip}")
        prev = None
        for step in range(a.steps):
            if step:
                rov.turn(a.direction, a.pulses)
            shots = []
            jpg, up = settle_capture(cam, a.settle)
            shots.append((jpg, up))
            for _ in range(a.shots - 1):
                time.sleep(a.shot_gap)
                shots.append(cam.capture())
            tof = rov.tof()               # cm straight ahead; the rover refreshes it every 2 s
            cur = gray(shots[0][0])
            dx, conf = shift_px(prev, cur) if prev is not None else (0.0, 0.0)
            deg = abs(dx) / PX_PER_DEG
            total_deg += deg if step else 0
            moved = step == 0 or abs(dx) >= a.min_shift or conf < 0.05
            stalls = 0 if moved else stalls + 1
            for k, (j, u) in enumerate(shots):
                name = f"{sid}_s{step:03d}_{k}.jpg"
                open(os.path.join(out, name), "wb").write(j)
                meta.write(json.dumps({"file": name, "step": step, "shot": k, "uptime_ms": u,
                                       "distance_m": a.distance, "shift_px": round(dx, 1),
                                       "shift_conf": round(conf, 3), "tof_cm": tof}) + "\n")
                n += 1
            meta.flush()
            print(f"step {step:3d}: shift {dx:+6.1f}px (conf {conf:.2f})  total ~{total_deg:5.0f} deg  ahead {tof} cm  "
                  f"photos {n}{'  NO TURN?' if not moved else ''}")
            prev = cur
            if stalls >= 3:
                print("stopping: 3 steps in a row without a visible turn (wheels/battery?)")
                break
    print(f"saved {n} photos to {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)
    c = sub.add_parser("calibrate")
    c.add_argument("--pulses", type=int, nargs="+", default=[1, 2, 4])
    c.add_argument("--direction", default="RIGHT", choices=["LEFT", "RIGHT"])
    c.add_argument("--settle", type=float, default=0.5)
    r = sub.add_parser("run")
    r.add_argument("--distance", type=float, required=True, help="rocket distance in metres; 0 = no rocket")
    r.add_argument("--note", default="")
    r.add_argument("--steps", type=int, default=36)
    r.add_argument("--pulses", type=int, default=1, help="100 ms turn pulses per step")
    r.add_argument("--direction", default="RIGHT", choices=["LEFT", "RIGHT"])
    r.add_argument("--shots", type=int, default=2, help="photos per step")
    r.add_argument("--shot-gap", type=float, default=0.3)
    r.add_argument("--settle", type=float, default=0.5)
    r.add_argument("--min-shift", type=float, default=2.0, help="px; below this the step counts as no turn")
    a = ap.parse_args()
    calibrate(a) if a.mode == "calibrate" else run(a)
