#!/usr/bin/env python3
"""Replay folders of 320x240 photos through the real pipeline (model + tin verifier).

    make                      # once, builds ./bench
    python3 replay.py --tin PHOTOS_WITH_TIN --no-tin PHOTOS_WITHOUT_TIN [--no-tin MORE ...]

Prints how often the tin is confirmed in the --tin folders (want high) and in the
--no-tin folders (want zero). Needs: pip install opencv-python numpy
"""
import argparse, glob, os, subprocess, sys, tempfile
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))

def run(frames):
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
        for fr in frames:
            f.write(cv2.cvtColor(fr, cv2.COLOR_BGR2RGB).tobytes())
        path = f.name
    out = subprocess.run([os.path.join(HERE, "bench"), path], capture_output=True, text=True).stdout
    os.unlink(path)
    res = []
    for line in out.strip().split("\n"):
        seg = [s.strip() for s in line.split("|")]
        fomo = [a.split(",") for a in seg[2].split()[1:]]
        status = int(seg[3].split()[1])
        blobs = [list(map(float, a.split(","))) for a in seg[4].split()[1:]]
        res.append((fomo, status, blobs))
    return res

def model_fired(r):
    return any(b[0] == "matcha" for b in r[0])

def confirmed(r, slack=10):
    """Model's matcha centroid lies inside a blob the verifier accepted (same rule as main.cpp)."""
    for b in r[0]:
        if b[0] != "matcha":
            continue
        x = 40 + (float(b[2]) + float(b[4]) / 2) * 2.5
        y = (float(b[3]) + float(b[5]) / 2) * 2.5
        for bl in r[2]:
            if bl[9] and bl[0] - slack <= x <= bl[2] + slack and bl[1] - slack <= y <= bl[3] + slack:
                return True
    return False

def report(folder, expect_tin):
    files = sorted(glob.glob(os.path.join(folder, "*.jpg")))
    frames = [f for f in (cv2.imread(p) for p in files) if f is not None and f.shape == (240, 320, 3)]
    if not frames:
        print(f"{folder}: no 320x240 .jpg files"); return
    res = run(frames)
    n = len(res)
    m = sum(model_fired(r) for r in res); c = sum(confirmed(r) for r in res); d = sum(r[1] for r in res)
    kind = "tin present " if expect_tin else "NO tin      "
    print(f"{kind} {folder}\n   frames {n} | model alone says tin: {m} ({100*m/n:.2f}%) | "
          f"model+verifier: {c} ({100*c/n:.2f}%) | too dark: {d}")

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tin", action="append", default=[], help="folder of photos that contain the tin")
    ap.add_argument("--no-tin", action="append", default=[], help="folder of photos without the tin")
    a = ap.parse_args()
    if not os.path.exists(os.path.join(HERE, "bench")):
        sys.exit("run `make` in this folder first")
    for f in a.tin: report(f, True)
    for f in a.no_tin: report(f, False)
