#!/usr/bin/env python3
"""Rough self-test of rocket_verifier.h using a few phone photos of the rocket.

Makes simulated ESP32-CAM frames (320x240, colour cast, lower saturation, noise,
heavy JPEG) at many distances / positions / exposures, plus negative frames
(background-only crops and hand-made look-alikes), and runs ./verifier_only.
This is a sanity check, NOT an accuracy score: real camera photos replace it.
"""
import os, subprocess, sys, tempfile
import cv2, numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W, H = 320, 240
# rocket boxes (x0, y0, x1, y1) in the original 1920x2560 photos
BOXES = {"1.png": (528, 673, 1497, 1926), "2.png": (383, 650, 1346, 1856), "3.png": (528, 719, 1479, 1902)}
rng = np.random.default_rng(1)

def camera(img, cast, gain):
    f = img.astype(np.float32) * gain
    f *= np.array(cast, np.float32)                       # BGR cast
    grey = f.mean(axis=2, keepdims=True)
    f = grey + (f - grey) * 0.8                           # OV2640 is less saturated
    f = cv2.GaussianBlur(f, (3, 3), 0.7) + rng.normal(0, 4, f.shape)
    f = np.clip(f, 0, 255).astype(np.uint8)
    ok, jpg = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 40])
    return cv2.imdecode(jpg, cv2.IMREAD_COLOR)

def window(photo, box, rocket_h, fx, fy):
    """Scale so the rocket is rocket_h px tall; place its centre at (fx*W, fy*H)."""
    s = rocket_h / (box[3] - box[1])
    im = cv2.resize(photo, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    cx, cy = (box[0] + box[2]) / 2 * s, (box[1] + box[3]) / 2 * s
    ox, oy = int(cx - fx * W), int(cy - fy * H)
    pad = 400
    im = cv2.copyMakeBorder(im, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
    return im[oy + pad:oy + pad + H, ox + pad:ox + pad + W], (
        int(box[0] * s - ox), int(box[1] * s - oy), int(box[2] * s - ox), int(box[3] * s - oy))

def run(frames):
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
        for fr in frames:
            f.write(cv2.cvtColor(fr, cv2.COLOR_BGR2RGB).tobytes())
    out = subprocess.run([os.path.join(HERE, "verifier_only"), f.name], capture_output=True, text=True).stdout
    os.unlink(f.name)
    res = []
    for line in out.strip().split("\n"):
        head, blobs = line.split("|")
        bl = [b.split(",") for b in blobs.split()]
        res.append(bl)
    return res

def main():
    photos = {k: cv2.imread(os.path.join(HERE, "ref_photos", k)) for k in BOXES}
    casts = [(1, 1, 1), (0.9, 1.08, 1.0), (1.1, 1.0, 0.9), (1.0, 1.05, 1.1)]
    pos, pos_meta = [], []
    for name, ph in photos.items():
        for rh in (25, 35, 50, 70, 100, 150, 200):
            for fx in (0.2, 0.5, 0.8):
                for gain in (0.55, 0.8, 1.0, 1.25):
                    cast = casts[rng.integers(len(casts))]
                    fr, box = window(ph, BOXES[name], rh, fx, 0.55)
                    pos.append(camera(fr, cast, gain)); pos_meta.append((name, rh, fx, gain, box))
    neg, neg_meta = [], []
    for name, ph in photos.items():                       # background-only crops
        b = BOXES[name]
        for (x0, y0, x1, y1) in [(0, 0, 1920, 640), (0, 1900, 1920, 2560), (0, 1000, 520, 1690), (1500, 900, 1920, 1715)]:
            crop = ph[y0:y1, x0:x1]
            for gain in (0.8, 1.0, 1.25):
                neg.append(camera(cv2.resize(crop, (W, H), interpolation=cv2.INTER_AREA), casts[rng.integers(4)], gain))
                neg_meta.append((name, "bg", (x0, y0)))
    for k in range(60):                                   # look-alikes on a wall-coloured scene
        fr = np.full((H, W, 3), (178, 196, 219), np.uint8)
        fr[150:] = (126, 156, 177)
        cx, cy, s = int(rng.integers(60, 260)), int(rng.integers(80, 170)), int(rng.integers(10, 40))
        kind = k % 6
        lime, dark, white = (0, 150, 135), (40, 42, 40), (190, 200, 205)
        if kind == 0: cv2.rectangle(fr, (cx - s, cy - s), (cx + s, cy + s), dark, -1)                  # black box
        if kind == 1: cv2.circle(fr, (cx, cy), s, lime, -1)                                             # tennis ball
        if kind == 2: cv2.ellipse(fr, (cx, cy), (s, int(s * 1.3)), 0, 0, 360, white, -1)                # white egg, no lime
        if kind == 3:                                                                                   # lime + dark, no white
            cv2.rectangle(fr, (cx - s, cy - 2 * s), (cx + s, cy), dark, -1); cv2.rectangle(fr, (cx - s, cy), (cx + s, cy + s // 3), lime, -1)
        if kind == 4:                                                                                   # dark shelf above lime item
            fr[:cy - s] = dark; cv2.circle(fr, (cx, cy + s // 2), s // 2, lime, -1)
        if kind == 5:                                                                                   # yellow (banana-ish)
            cv2.ellipse(fr, (cx, cy), (int(s * 1.5), s // 2), 20, 0, 360, (30, 200, 230), -1)
        neg.append(camera(fr, casts[rng.integers(4)], 1.0)); neg_meta.append(("synthetic", kind, (cx, cy, s)))

    rp, rn = run(pos), run(neg)
    hit = 0
    miss_by = {}
    for r, (name, rh, fx, gain, box) in zip(rp, pos_meta):
        ok = False
        for b in r:
            if b[8] == "1":
                bx = list(map(int, b[:4]))
                cx, cy = (bx[0] + bx[2]) / 2, (bx[1] + bx[3]) / 2
                if box[0] - 10 <= cx <= box[2] + 10 and box[1] - 10 <= cy <= box[3] + 10: ok = True
        hit += ok
        if not ok:
            why = ",".join(b[9] for b in r) or "no lime"
            miss_by.setdefault((rh, why), 0); miss_by[(rh, why)] += 1
    fp = [(m, r) for r, m in zip(rn, neg_meta) if any(b[8] == "1" for b in r)]
    print(f"rocket frames : {hit}/{len(pos)} found ({100*hit/len(pos):.1f}%)")
    print(f"no-rocket     : {len(fp)}/{len(neg)} false alarms")
    if "-v" in sys.argv:
        for k, v in sorted(miss_by.items()): print("  miss", k, v)
        for m, r in fp: print("  FALSE", m, r)
    if "--save" in sys.argv:
        os.makedirs(os.path.join(HERE, "synth_out"), exist_ok=True)
        for i, fr in enumerate(pos[::12]): cv2.imwrite(os.path.join(HERE, "synth_out", f"pos_{i}.jpg"), fr)

if __name__ == "__main__":
    main()
