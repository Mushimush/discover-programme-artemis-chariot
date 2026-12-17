#!/usr/bin/env python3
"""Unattended capture -> label -> train rounds. The rover only turns on the spot.

    python3 auto/overnight.py --distance 1.0 --hours 8
    python3 auto/overnight.py --distance 1.0 --rounds 1 --no-train     # short supervised try

One round = one slow turn with photos (auto/capture_session.py, which also logs
the distance sensor at every step), then automatic labelling of that session
(auto/label.py). Every --train-every rounds the labelled photos go to Edge
Impulse and a new model is trained and downloaded to data/models/vN.zip
(auto/ei.py all). Nothing is installed on the camera: do that by cable with
auto/deploy.py once a model is chosen.

Nothing drives forward or backward. Rover FORWARD/BACKWARD run until a STOP
arrives, so they are not safe to use with nobody watching; turns are 0.1 s
pulses that end by themselves.

Stops when: the time or round limit is reached, two turns in a row end early
(wheels stalled, battery flat), or the boards stay off the network for
--offline-min minutes. The wheels are stopped and the camera paused on exit.
Everything is logged to data/overnight/<start time>.log, with a summary at the end.
"""
import argparse, datetime, glob, json, os, re, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SESSIONS = os.path.join(ROOT, "data", "sessions")
MODELS = os.path.join(ROOT, "data", "models")
OUT = os.path.join(ROOT, "data", "overnight")
LABEL_PY = os.path.join(ROOT, ".venv-label", "bin", "python")
sys.path.insert(0, HERE)
import devices  # noqa: E402

LOG = None


def say(msg):
    line = f"{datetime.datetime.now():%H:%M:%S} {msg}"
    print(line, flush=True)
    LOG.write(line + "\n")
    LOG.flush()


def run(cmd, timeout):
    """Run one step, copy its output to the log, return (ok, output)."""
    try:
        r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=timeout)
        out, ok = r.stdout + r.stderr, r.returncode == 0
    except subprocess.TimeoutExpired as e:
        out, ok = (e.stdout or "") + f"\n(timed out after {timeout} s)", False
    for line in out.strip().split("\n")[-12:]:
        say("    " + line)
    return ok, out


def boards_online(wait_min):
    """True once both boards answer; False after wait_min minutes without them."""
    t0 = time.time()
    while True:
        try:
            devices.Camera(); devices.Rover()
            return True
        except Exception as e:
            if time.time() - t0 > wait_min * 60:
                say(f"boards still off the network after {wait_min} min: {e}")
                return False
            say(f"waiting for the boards ({e})")
            time.sleep(30)


def stop_all():
    for kind, f in (("rover", lambda: devices.Rover().stop()), ("camera", lambda: devices.Camera().pause(True))):
        try:
            f()
        except Exception as e:
            say(f"could not reach the {kind} to stop it: {e}")


def next_model():
    n = [int(m.group(1)) for f in glob.glob(os.path.join(MODELS, "v*.zip")) if (m := re.search(r"v(\d+)\.zip$", f))]
    return f"v{max(n, default=0) + 1}"


def tally(sid):
    try:
        v = json.load(open(os.path.join(SESSIONS, sid, "labels.json"))).values()
        return {s: sum(x["status"] == s for x in v) for s in ("rocket", "none", "review")}
    except Exception:
        return {}


def main():
    global LOG
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--distance", type=float, required=True, help="rover to rocket, metres (0 = no rocket in the room)")
    ap.add_argument("--hours", type=float, default=8)
    ap.add_argument("--rounds", type=int, default=0, help="stop after this many rounds (0 = until the time is up)")
    ap.add_argument("--steps", type=int, default=48, help="turn steps per round")
    ap.add_argument("--train-every", type=int, default=6, help="train a new model every N rounds")
    ap.add_argument("--no-train", action="store_true")
    ap.add_argument("--offline-min", type=float, default=30)
    ap.add_argument("--note", default="overnight")
    a = ap.parse_args()

    os.makedirs(OUT, exist_ok=True)
    start = datetime.datetime.now()
    LOG = open(os.path.join(OUT, f"{start:%Y%m%d_%H%M%S}.log"), "w")
    end = time.time() + a.hours * 3600
    done, short, since_train, models, why = [], 0, 0, [], "time is up"
    say(f"start: distance {a.distance} m, up to {a.hours} h, {a.steps} steps per round")
    try:
        k = 0
        while time.time() < end:
            if a.rounds and k >= a.rounds:
                why = f"{a.rounds} round(s) done"; break
            if not boards_online(a.offline_min):
                why = "boards off the network"; break
            k += 1
            # vary the turn: direction and step size alternate, so headings differ between rounds
            direction, pulses = ("RIGHT", "LEFT")[k % 2], (1, 2)[(k // 2) % 2]
            say(f"round {k}: turning {direction}, {pulses} pulse(s) per step")
            ok, out = run([sys.executable, "auto/capture_session.py", "run", "--distance", str(a.distance),
                           "--steps", str(a.steps), "--pulses", str(pulses), "--direction", direction,
                           "--note", f"{a.note} round {k}"], timeout=1800)
            m = re.search(r"saved (\d+) photos to .*/([^/\s]+)", out)
            if not m:
                say("capture failed, retrying after a minute"); time.sleep(60); continue
            photos, sid = int(m.group(1)), m.group(2)
            stalled = "without a visible turn" in out
            short = short + 1 if stalled else 0
            ok, _ = run([LABEL_PY, "auto/label.py", "--only", sid], timeout=3600)
            t = tally(sid)
            done.append({"session": sid, "photos": photos, "stalled": stalled, "labels": t})
            say(f"round {k}: {photos} photos, labels {t}" + ("  (turn stalled)" if stalled else ""))
            if short >= 2:
                why = "two turns in a row stalled (wheels or battery)"; break
            since_train += 1
            if not a.no_train and since_train >= a.train_every:
                name = next_model()
                say(f"training {name} on everything labelled so far")
                ok, _ = run([sys.executable, "auto/ei.py", "all", "--name", name], timeout=3 * 3600)
                models.append({"name": name, "ok": ok, "after_round": k})
                since_train = 0
    except KeyboardInterrupt:
        why = "stopped by hand"
    finally:
        stop_all()
        summary = {"started": f"{start:%Y-%m-%d %H:%M}", "ended": f"{datetime.datetime.now():%Y-%m-%d %H:%M}",
                   "stopped_because": why, "rounds": len(done), "photos": sum(d["photos"] for d in done),
                   "labels": {s: sum(d["labels"].get(s, 0) for d in done) for s in ("rocket", "none", "review")},
                   "models": models, "sessions": done}
        json.dump(summary, open(LOG.name.replace(".log", ".json"), "w"), indent=1)
        say(f"finished: {why}. {summary['rounds']} rounds, {summary['photos']} photos, labels {summary['labels']}, "
            f"models {[m['name'] for m in models if m['ok']]}")


if __name__ == "__main__":
    main()
