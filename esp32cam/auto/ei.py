#!/usr/bin/env python3
"""Edge Impulse: upload labelled photos, set up the impulse, train, download.

    python3 auto/ei.py upload             # new labelled photos -> training/testing
    python3 auto/ei.py setup              # impulse: 96x96 RGB, fit-short (matches firmware), FOMO
    python3 auto/ei.py features           # turn photos into model inputs
    python3 auto/ei.py train [--cycles 60]
    python3 auto/ei.py build [--name v1]  # Arduino library -> data/models/<name>.zip
    python3 auto/ei.py all --name v1      # everything above, in order

Credentials: bench/.ei_api_key and bench/.ei_project_id (git-ignored).

Split: inside each session the LAST 20% of photos (in capture order) go to the
test set, the rest to training. Neighbouring photos are near-copies, so a random
split would leak; a block at the end of each session is the honest option when
a distance has only one session. Uploaded files are tracked in
data/ei_uploaded.json so re-running only sends new photos.
"""
import argparse, json, os, sys, time, urllib.request
import requests

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "data")
SESSIONS = os.path.join(DATA, "sessions")
TRACK = os.path.join(DATA, "ei_uploaded.json")
KEY = open(os.path.join(ROOT, "bench", ".ei_api_key")).read().strip()
PID = int(open(os.path.join(ROOT, "bench", ".ei_project_id")).read().strip())
API = f"https://studio.edgeimpulse.com/v1/api/{PID}"
INGEST = "https://ingestion.edgeimpulse.com/api"
H = {"x-api-key": KEY}
LABEL = "rocket"
TEST_FRACTION = 0.2


def call(method, path, **kw):
    r = requests.request(method, API + path, headers=H, timeout=120, **kw)
    r.raise_for_status()
    j = r.json()
    if not j.get("success", True):
        raise RuntimeError(f"{method} {path}: {j.get('error')}")
    return j


def wait(job_id, what):
    t0, seen = time.time(), 0
    while True:
        j = call("GET", f"/jobs/{job_id}/status")["job"]
        try:  # stream new log lines
            logs = call("GET", f"/jobs/{job_id}/stdout?limit=500").get("stdout", [])
            new = [l["data"].rstrip() for l in reversed(logs)][seen:]
            seen += len(new)
            for line in new:
                if line.strip():
                    print("   ", line[:160], flush=True)
        except Exception:
            pass
        if j.get("finished"):
            ok = j.get("finishedSuccessful")
            print(f"{what}: {'done' if ok else 'FAILED'} in {time.time() - t0:.0f}s", flush=True)
            if not ok:
                sys.exit(1)
            return
        time.sleep(10)


def upload(a):
    done = json.load(open(TRACK)) if os.path.exists(TRACK) else {}
    batches = {"training": [], "testing": []}
    for sid in sorted(os.listdir(SESSIONS)):
        p = os.path.join(SESSIONS, sid, "labels.json")
        if not os.path.exists(p):
            continue
        labels = json.load(open(p))
        files = sorted(f for f, v in labels.items() if v["status"] in ("rocket", "none"))
        n_test = int(round(len(files) * TEST_FRACTION))
        for i, f in enumerate(files):
            if f in done:
                continue
            cat = "testing" if i >= len(files) - n_test else "training"
            batches[cat].append((sid, f, labels[f]))
    for cat, items in batches.items():
        for k in range(0, len(items), 50):
            chunk = items[k:k + 50]
            bbl = {"version": 1, "type": "bounding-box-labels", "boundingBoxes": {}}
            files = []
            for sid, f, v in chunk:
                boxes = []
                if v["status"] == "rocket":
                    x0, y0, x1, y1 = v["box"]
                    boxes.append({"label": LABEL, "x": int(round(x0)), "y": int(round(y0)),
                                  "width": int(round(x1 - x0)), "height": int(round(y1 - y0))})
                bbl["boundingBoxes"][f] = boxes
                files.append(("data", (f, open(os.path.join(SESSIONS, sid, f), "rb"), "image/jpeg")))
            files.append(("data", ("bounding_boxes.labels", json.dumps(bbl).encode(), "application/json")))
            r = requests.post(f"{INGEST}/{cat}/files", headers={**H, "x-disallow-duplicates": "1"},
                              files=files, timeout=300)
            if r.status_code != 200:
                raise RuntimeError(f"upload failed {r.status_code}: {r.text[:300]}")
            for sid, f, v in chunk:
                done[f] = cat
            json.dump(done, open(TRACK, "w"))
            print(f"{cat}: {min(k + 50, len(items))}/{len(items)}", flush=True)
    n = {c: sum(v == c for v in done.values()) for c in ("training", "testing")}
    print(f"uploaded in total: {n}")


def setup(a):
    call("POST", "/impulse", json={
        "name": "rocket-fomo",
        "inputBlocks": [{"id": 1, "type": "image", "name": "Image", "title": "Image data",
                         "imageWidth": 96, "imageHeight": 96, "resizeMode": "fit-short"}],
        "dspBlocks": [{"id": 2, "type": "image", "name": "Image", "title": "Image", "axes": ["image"],
                       "implementationVersion": 1, "input": 1}],
        "learnBlocks": [{"id": 3, "type": "keras-object-detection", "name": "Object detection",
                         "title": "Object detection (Images)", "dsp": [2]}],
    })
    call("POST", "/dsp/2", json={"config": {"channels": "RGB"}})
    print("impulse set: 96x96 RGB, fit-short, FOMO")


def features(a):
    job = call("POST", "/jobs/generate-features", json={"dspId": 2})["id"]
    wait(job, "features")


def train(a):
    params = {"mode": "visual", "visualLayers": [{"type": "fomo_mobilenet_v2_a35"}],
              "trainingCycles": a.cycles, "learningRate": 0.001, "batchSize": 32,
              "augmentationPolicyImage": "all", "profileInt8": True}
    call("POST", "/training/keras/3", json=params)
    job = call("POST", "/jobs/train/keras/3", json=params)["id"]   # the job takes the settings too
    wait(job, "training")
    try:
        m = call("GET", "/training/keras/3/metadata")
        for mod in m.get("modelValidationMetrics", []):
            print(f"  {mod.get('type')}: F1 {mod.get('accuracy')}  {json.dumps(mod.get('additionalMetrics', ''))[:300]}")
    except Exception as e:
        print("metrics unavailable:", e)


def build(a):
    job = call("POST", "/jobs/build-ondevice-model?type=arduino",
               json={"engine": "tflite-eon", "modelType": "int8"})["id"]
    wait(job, "arduino build")
    os.makedirs(os.path.join(DATA, "models"), exist_ok=True)
    out = os.path.join(DATA, "models", f"{a.name}.zip")
    r = requests.get(f"{API}/deployment/download?type=arduino&modelType=int8&engine=tflite-eon",
                     headers=H, timeout=300)
    r.raise_for_status()
    open(out, "wb").write(r.content)
    print(f"saved {out} ({len(r.content) // 1024} KB)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("step", choices=["upload", "setup", "features", "train", "build", "all"])
    ap.add_argument("--cycles", type=int, default=60)
    ap.add_argument("--name", default="v1")
    a = ap.parse_args()
    for s in (["upload", "setup", "features", "train", "build"] if a.step == "all" else [a.step]):
        print(f"== {s}", flush=True)
        globals()[s](a)
