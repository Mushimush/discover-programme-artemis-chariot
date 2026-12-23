#!/usr/bin/env python3
"""Auto-label capture sessions with OWLv2 (open-vocabulary detector, runs locally).

    .venv-label/bin/python auto/label.py                 # new photos in every session
    .venv-label/bin/python auto/label.py --redo SESSION  # one session again ("all" = every one)

Two independent cues from one OWLv2 pass per photo:
  * text   - "a toy rocket": puts the box in the right place but scores low (0.1-0.3)
  * image  - example crops of the rocket (data/rocket_queries/*.jpg): scores high,
             but also fires on look-alikes (dumbbells, dark round things)
A photo is labelled "rocket" only when both cues pick the SAME box (IoU >= 0.5)
and both are confident enough; clearly empty photos are "none"; the rest go to
review (auto/review.py). Sessions recorded with distance 0 are "none" by
definition (nobody put the rocket there); their strong image-cue hits are kept as
"hard" negatives, which are the most useful ones for training.

Writes data/sessions/<id>/labels.json:
    {"file": {"status": "rocket"|"none"|"review", "box": [x0,y0,x1,y1] or null,
              "text": score, "image": score, "iou": agreement, "why": reason, "hard": bool}}
Boxes are camera pixels (320x240). Photos already labelled are skipped, and a
"reviewed": true entry is never overwritten, even with --redo.
"""
import argparse, glob, json, os, time
import torch
from PIL import Image
from transformers import Owlv2ForObjectDetection, Owlv2Processor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SESSIONS = os.path.join(ROOT, "data", "sessions")
QUERY_DIR = os.path.join(ROOT, "data", "rocket_queries")
MODEL = "google/owlv2-base-patch16-ensemble"
TEXT = ["a toy rocket", "a white and green toy rocket"]
T_TEXT, T_IMG, T_IOU = 0.01, 0.90, 0.5      # all three needed for "rocket" (agreement is the strong signal)
N_TEXT, N_IMG = 0.06, 0.50                  # both below -> "none" (rocket out of view)


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - ix * iy
    return ix * iy / u if u > 0 else 0.0


def sane(box, w=320, h=240):
    bw, bh = box[2] - box[0], box[3] - box[1]
    if bw < 6 or bh < 6:
        return "too small"
    if bw * bh > 0.8 * w * h:
        return "almost whole frame"
    if not 0.4 <= bw / bh <= 1.6:
        return f"odd shape {bw / bh:.2f}"
    return ""


class Owl:
    """Standard OWLv2 text detection (one forward pass per photo); the image cue
    reuses that pass's feature map with query embeddings computed once from the
    example crops, exactly as Owlv2ForObjectDetection.image_guided_detection does."""

    def __init__(self):
        self.dev = "mps" if torch.backends.mps.is_available() else "cpu"
        self.proc = Owlv2Processor.from_pretrained(MODEL)
        self.m = Owlv2ForObjectDetection.from_pretrained(MODEL).eval().to(self.dev)
        crops = [Image.open(f).convert("RGB") for f in sorted(glob.glob(os.path.join(QUERY_DIR, "*.jpg")))]
        if not crops:
            raise SystemExit(f"no example crops in {QUERY_DIR}")
        qs = []
        with torch.no_grad():
            for c in crops:
                px = self.proc(images=c, return_tensors="pt")["pixel_values"].to(self.dev)
                fm = self.m.image_embedder(pixel_values=px)[0]
                b, h, w, d = fm.shape
                q, _, _ = self.m.embed_image_query(fm.reshape(b, h * w, d), fm)
                qs.append(q.reshape(-1, q.shape[-1]))
        self.img_q = torch.cat(qs)[None]                       # [1, n_crops, d]
        print(f"OWLv2 on {self.dev}: {len(TEXT)} text + {len(crops)} image queries", flush=True)

    def __call__(self, im):
        """(text_score, text_box, img_score, img_box) in camera pixels for one photo."""
        with torch.no_grad():
            inp = self.proc(text=[TEXT], images=im, return_tensors="pt").to(self.dev)
            o = self.m(**inp)
            fm = o.image_embeds
            b, h, w, d = fm.shape
            il, _ = self.m.class_predictor(fm.reshape(b, h * w, d), self.img_q)
            t_scores = torch.sigmoid(o.logits[0]).max(-1).values
            i_scores = torch.sigmoid(il[0]).max(-1).values
            boxes = o.pred_boxes[0]
        side = max(im.size)
        row = []
        for sc in (t_scores, i_scores):
            k = int(sc.argmax())
            cx, cy, bw, bh = (boxes[k] * side).tolist()
            box = [round(max(0.0, min(v, lim)), 1) for v, lim in
                   zip((cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2), (im.size[0], im.size[1]) * 2)]
            row += [round(sc[k].item(), 3), box]
        return tuple(row)


def decide(dist, ts, tb, is_, ib):
    agree = iou(tb, ib)
    if dist == 0:
        return "none", None, agree, "no-rocket session", is_ >= T_IMG
    if ts < N_TEXT and is_ < N_IMG:
        return "none", None, agree, "rocket out of view", False
    if ts >= T_TEXT and is_ >= T_IMG and agree >= T_IOU and not sane(ib):
        return "rocket", ib, agree, "", False
    why = sane(ib) or ("cues disagree on the box" if agree < T_IOU else f"weak (text {ts:.2f}, image {is_:.2f})")
    return "review", ib, agree, why, False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--redo", nargs="*", default=[])
    ap.add_argument("--only", nargs="*", default=[], help="label only these sessions")
    ap.add_argument("--limit", type=int, default=0, help="test: label at most N photos per session, no save")
    a = ap.parse_args()
    owl = Owl()
    for sid in sorted(os.listdir(SESSIONS)):
        d = os.path.join(SESSIONS, sid)
        if not os.path.isfile(os.path.join(d, "session.json")):
            continue
        out = os.path.join(d, "labels.json")
        dist = json.load(open(os.path.join(d, "session.json"))).get("distance_m")   # None: a saved run, distance not known
        old = json.load(open(out)) if os.path.exists(out) else {}
        redo = sid in a.redo or "all" in a.redo
        labels = {f: v for f, v in old.items() if v.get("reviewed") or not redo}
        files = sorted(f for f in os.listdir(d) if f.endswith(".jpg") and f not in labels)
        if not files:
            continue
        if a.only and sid not in a.only:
            continue
        t0 = time.time()
        for k, f in enumerate(files):
            ts, tb, is_, ib = owl(Image.open(os.path.join(d, f)).convert("RGB"))
            st, box, agree, why, hard = decide(dist, ts, tb, is_, ib)
            labels[f] = {"status": st, "box": box, "text": ts, "image": is_, "iou": round(agree, 2),
                         "why": why, "hard": hard, "cand": ib}
            if (k + 1) % 50 == 0:
                json.dump(labels, open(out, "w"), indent=1)   # checkpoint
                print(f"  {sid}: {k + 1}/{len(files)}", flush=True)
        json.dump(labels, open(out, "w"), indent=1)
        c = {s: sum(v["status"] == s for v in labels.values()) for s in ("rocket", "none", "review")}
        hard = sum(v.get("hard", False) for v in labels.values())
        print(f"{sid}: +{len(files)} in {time.time() - t0:.0f}s -> {c}" + (f", {hard} hard negatives" if hard else ""),
              flush=True)


if __name__ == "__main__":
    main()
