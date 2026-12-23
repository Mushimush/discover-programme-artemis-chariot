#!/usr/bin/env python3
"""Save the pictures of the rover's last run as training photos.

During a run the camera keeps its last pictures in memory (WiFi is off, so nothing
is sent). This tool fetches them afterwards and files them as a new session in
data/sessions/, next to what the model said about each picture. Run it after any
run worth keeping: a run in a new room, a run that failed, a run that went well.

    python3 auto/save_run.py --place "classroom, afternoon"
    python3 auto/save_run.py --rover 192.168.1.50 --place "corridor"

What it does: asks the rover board to switch the camera's WiFi on (the rover
passes this to the camera over their wire), downloads the pictures, then switches
the camera's WiFi off again. The pictures are lost when the next run starts or the
rover is switched off, so run this first.

The photos still need labelling (auto/label.py, then auto/review.py) before
they are uploaded for training (auto/ei.py).
"""
import argparse, datetime, json, os, sys, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
SESSIONS = os.path.join(os.path.dirname(HERE), "data", "sessions")


def get(url, timeout=6.0, tries=4):
    last = None
    for _ in range(tries):
        try:
            with urllib.request.urlopen(url, timeout=timeout) as r:
                return r.read()
        except Exception as e:           # a slow moment on the WiFi: try again
            last = e
            time.sleep(1)
    raise RuntimeError(f"no answer from {url}: {last}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--rover", default="rover.local", help="the rover's name or address (default rover.local)")
    ap.add_argument("--place", default="", help="where this run happened, e.g. \"classroom, afternoon\"")
    args = ap.parse_args()
    rover = f"http://{args.rover}"

    health = json.loads(get(rover + "/health", 8))
    if health["run"]["active"]:
        sys.exit("A run is in progress. Wait for it to end (or press STOP), then try again.")
    if not health["cam_link"]["alive"]:
        sys.exit("The rover hears nothing from the camera. Check the camera's power and its wire.")
    result, seconds = health["run"]["result"], health["run"]["seconds"]
    detlog = get(rover + "/detlog").decode(errors="replace")
    said = {}                                  # picture number -> what the model said
    for line in detlog.split("\n")[1:]:
        if "," not in line:
            continue
        f = line.split(",", 1)[1].split("|")
        if len(f) >= 8:
            said[int(f[0])] = {"model_seen": f[1] == "1", "model_conf": int(f[4]), "command": f[7]}

    print("Switching the camera's WiFi on ...")
    get(rover + "/cmd?action=CAM_WIFI_ON")
    try:
        cam, t0 = None, time.time()
        while time.time() - t0 < 60:
            net = json.loads(get(rover + "/health", 8))["cam_net"]
            if net["ip"] not in ("-", "0.0.0.0", ""):
                cam = f"http://{net['ip']}"
                break
            time.sleep(1)
        if not cam:
            sys.exit("The camera did not join the WiFi within 60 s. Is the battery low, or the router far away?")
        listing = json.loads(get(cam + "/runframe", 8))
        frames = listing["frames"]
        if not frames:
            sys.exit("The camera holds no pictures. They are lost when a new run starts or the rover is switched off.")
        sid = datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + "_run"
        folder = os.path.join(SESSIONS, sid)
        os.makedirs(folder)
        json.dump({"session": sid, "kind": "run", "result": result, "seconds": seconds, "note": args.place},
                  open(os.path.join(folder, "session.json"), "w"))
        open(os.path.join(folder, "detlog.txt"), "w").write(detlog)
        saved = 0
        with open(os.path.join(folder, "meta.jsonl"), "w") as meta:
            for i, (frame, ms) in enumerate(frames):
                try:
                    body = get(f"{cam}/runframe?i={i}", 12, tries=6)
                except RuntimeError:
                    continue
                if len(body) < 1000 or body[:2] != b"\xff\xd8" or body[-2:] != b"\xff\xd9":
                    continue                   # not a whole picture
                name = f"{sid}_{i:04d}.jpg"
                open(os.path.join(folder, name), "wb").write(body)
                meta.write(json.dumps({"file": name, "frame": frame, "run_ms": ms, **said.get(frame, {})}) + "\n")
                saved += 1
                print(f"\r  {saved} of {len(frames)} pictures", end="", flush=True)
        print(f"\nSaved {saved} pictures of the run ({result}, {seconds} s) in {folder}")
    finally:
        try:
            get(rover + "/cmd?action=CAM_WIFI_OFF")
            print("Camera WiFi switched off again.")
        except RuntimeError:
            print("Could not reach the rover to switch the camera's WiFi off. Switch the rover off and on to be sure.")


if __name__ == "__main__":
    main()
