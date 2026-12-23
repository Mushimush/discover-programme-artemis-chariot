#!/usr/bin/env python3
"""Capture GUI: a local web page to collect training photos by hand.

    python3 auto/capture_gui.py                    # then open http://127.0.0.1:8765
    python3 auto/capture_gui.py --rover rover-3    # your own rover, when several share one WiFi
    python3 auto/capture_gui.py 192.168.1.50       # a camera that is already on WiFi, by address

The camera's WiFi is normally off. This tool asks the rover board to switch it
on (the rover passes that to the camera over their wire), and switches it off
again when you close the tool with Ctrl+C. So the rover must be switched on.

Shows what the camera sees (about 1-2 frames a second), lets you pick the
rocket distance, and start/stop a recording round. Each round is its own
session in data/sessions/<id>/ (same layout as hand_session.py). Photos that
are almost identical to the last saved one are skipped. A STOP WHEELS button
stops the rover. The camera's detection stays paused the whole time.
Served on localhost only.
"""
import argparse, datetime, http.server, json, os, signal, socket, socketserver, sys, threading, time, urllib.parse, urllib.request
import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from devices import Camera, Rover  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SESSIONS = os.path.join(ROOT, "data", "sessions")
PORT = 8765
MIN_CHANGE = 1.0

state = {"latest": None, "rec": None, "msg": "", "lock": threading.Lock()}


def camera_through_rover(name):
    """Ask the rover board to switch the camera's WiFi on; return (rover address, camera address)."""
    host = name if name.replace(".", "").isdigit() or name.endswith(".local") else name + ".local"
    try:
        rover_ip = socket.gethostbyname(host)      # look the name up once; it is slow on some computers
    except OSError:
        sys.exit(f"Cannot find {host} on this WiFi. Is the rover switched on, and is this computer on the same WiFi?")
    print("Rover found. Switching the camera's WiFi on ...", flush=True)
    urllib.request.urlopen(f"http://{rover_ip}/cmd?action=CAM_WIFI_ON", timeout=6).read()
    t0 = time.time()
    while time.time() - t0 < 60:
        try:
            h = json.loads(urllib.request.urlopen(f"http://{rover_ip}/health", timeout=6).read())
            if h["cam_net"]["ip"] not in ("-", "0.0.0.0", ""):
                return rover_ip, h["cam_net"]["ip"]
        except Exception:
            pass
        time.sleep(1)
    camera_wifi_off(rover_ip)
    sys.exit("The camera did not join the WiFi within 60 s. Check the camera's wire and the battery, then try again.")


def camera_wifi_off(rover_ip):
    try:
        urllib.request.urlopen(f"http://{rover_ip}/cmd?action=CAM_WIFI_OFF", timeout=6).read()
        print("Camera WiFi switched off again.", flush=True)
    except Exception:
        print("Could not reach the rover to switch the camera's WiFi off. Switch the rover off and on to be sure.", flush=True)


ap = argparse.ArgumentParser(description="Collect training photos by hand.")
ap.add_argument("camera", nargs="?", help="address of a camera that is already on WiFi (normally not needed)")
ap.add_argument("--rover", default="rover", help="your rover's name (default: rover)")
args = ap.parse_args()
ROVER_IP = None
if args.camera:
    cam = Camera(args.camera)
else:
    ROVER_IP, cam_ip = camera_through_rover(args.rover)
    cam = Camera(cam_ip)
for _ in range(10):                     # the camera's web server needs a moment after joining
    try:
        cam.pause(True)
        break
    except Exception:
        time.sleep(1)


def rover():
    try:
        return Rover(ROVER_IP)
    except Exception:
        return None


def loop():
    last = None
    while True:
        try:
            jpg, up = cam.capture()
        except Exception as e:
            state["msg"] = f"camera: {e}"
            time.sleep(1)
            continue
        if state["msg"].startswith("camera:"):
            state["msg"] = ""          # the camera is answering again
        state["latest"] = jpg
        rec = state["rec"]
        if not rec:
            last = None
            continue
        g = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
        if g is None:
            continue
        small = cv2.resize(g, (80, 60)).astype(np.int16)
        if last is not None and np.abs(small - last).mean() < MIN_CHANGE:
            rec["skipped"] += 1
            continue
        with state["lock"]:
            if state["rec"] is not rec:
                continue
            name = f"{rec['sid']}_{rec['n']:04d}.jpg"
            open(os.path.join(rec["dir"], name), "wb").write(jpg)
            rec["meta"].write(json.dumps({"file": name, "t": round(time.time() - rec["t0"], 2),
                                          "uptime_ms": up, "distance_m": rec["distance"]}) + "\n")
            rec["meta"].flush()
            rec["n"] += 1
        last = small


def start(distance, note):
    stop()
    sid = datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + f"_hand_d{distance:g}"
    d = os.path.join(SESSIONS, sid)
    os.makedirs(d)
    json.dump({"session": sid, "kind": "hand", "distance_m": distance, "note": note},
              open(os.path.join(d, "session.json"), "w"), indent=1)
    state["rec"] = {"sid": sid, "dir": d, "distance": distance, "n": 0, "skipped": 0,
                    "t0": time.time(), "meta": open(os.path.join(d, "meta.jsonl"), "w")}


def stop():
    with state["lock"]:
        rec, state["rec"] = state["rec"], None
    if rec:
        rec["meta"].close()
        if rec["n"] == 0:
            import shutil
            shutil.rmtree(rec["dir"], ignore_errors=True)
        state["msg"] = f"saved {rec['n']} photos to {rec['sid']}"


def totals():
    out = {}
    if os.path.isdir(SESSIONS):
        for s in sorted(os.listdir(SESSIONS)):
            try:
                d = json.load(open(os.path.join(SESSIONS, s, "session.json")))["distance_m"]
            except Exception:
                continue
            n = len([f for f in os.listdir(os.path.join(SESSIONS, s)) if f.endswith(".jpg")])
            key = "no rocket" if d == 0 else f"{d:g} m"
            out[key] = out.get(key, 0) + n
    return out


PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>Rocket capture</title>
<style>
body{font:15px system-ui,sans-serif;margin:20px;background:#111;color:#eee}
#v{width:640px;height:480px;background:#000;border:3px solid #444;border-radius:6px;display:block}
#v.rec{border-color:#e33}
.row{margin:12px 0;display:flex;gap:8px;flex-wrap:wrap;align-items:center}
button{font:inherit;padding:9px 16px;border-radius:6px;border:1px solid #555;background:#2a2a2a;color:#eee;cursor:pointer}
button.sel{background:#2f6fdf;border-color:#2f6fdf}
#go{background:#1a8a3a;border-color:#1a8a3a;font-weight:600}
#go.rec{background:#c22;border-color:#c22}
#halt{background:#552;border-color:#aa4}
input{font:inherit;padding:8px;width:340px;background:#222;color:#eee;border:1px solid #555;border-radius:6px}
#st{font-size:18px;font-weight:600}
table{border-collapse:collapse}td{padding:2px 12px 2px 0}
.tips{color:#aaa;max-width:640px}
</style></head><body>
<img id="v">
<div class="row" id="dist"></div>
<div class="row"><input id="note" placeholder="note (optional): e.g. kitchen, lamp on">
<button id="go">● Start recording</button> <button id="halt">STOP WHEELS</button></div>
<div class="row"><span id="st">idle</span></div>
<div class="row"><table id="tot"></table></div>
<p class="tips">Move slowly. Slide left/right, turn it to show every side, tilt a little,
use the edges of the picture, and take it out of view for a few seconds each round.
Keep hands out of view as much as you can. "No rocket": hide it and point the camera around the room.</p>
<script>
const D=[0.3,0.6,1,1.5,2,0];let dist=0.3,rec=false;
const dv=document.getElementById('dist');
D.forEach(d=>{const b=document.createElement('button');b.textContent=d?d+' m':'no rocket';
 b.onclick=()=>{dist=d;[...dv.children].forEach(x=>x.classList.toggle('sel',x===b))};
 if(d===dist)b.classList.add('sel');dv.appendChild(b)});
const go=document.getElementById('go');
go.onclick=async()=>{await fetch(rec?'/api/stop':'/api/start?distance='+dist+'&note='+
 encodeURIComponent(document.getElementById('note').value));poll()};
document.getElementById('halt').onclick=()=>fetch('/api/halt').then(poll);
const v=document.getElementById('v');
function frame(){const i=new Image();i.onload=()=>{v.src=i.src;setTimeout(frame,150)};
 i.onerror=()=>setTimeout(frame,1000);i.src='/latest.jpg?'+Date.now()}
frame();
async function poll(){const s=await (await fetch('/api/status')).json();rec=!!s.rec;
 go.textContent=rec?'■ Stop recording':'● Start recording';go.classList.toggle('rec',rec);v.classList.toggle('rec',rec);
 document.getElementById('st').textContent=rec?`REC ${s.rec.distance?s.rec.distance+' m':'no rocket'}: ${s.rec.n} saved, ${s.rec.skipped} skipped (too similar), ${s.rec.secs}s`:(s.msg||'idle');
 document.getElementById('tot').innerHTML='<tr><td><b>Photos so far</b></td></tr>'+
  Object.entries(s.totals).map(([k,n])=>`<tr><td>${k}</td><td>${n}</td></tr>`).join('')}
setInterval(poll,1000);poll();
</script></body></html>"""


class H(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, ctype="application/json", code=200):
        if isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urllib.parse.urlparse(self.path)
        q = dict(urllib.parse.parse_qsl(u.query))
        if u.path == "/":
            return self.send(PAGE, "text/html; charset=utf-8")
        if u.path == "/latest.jpg":
            j = state["latest"]
            return self.send(j, "image/jpeg") if j else self.send(b"", "image/jpeg", 503)
        if u.path == "/api/start":
            start(float(q.get("distance", 0)), q.get("note", ""))
            return self.send('{"ok":true}')
        if u.path == "/api/stop":
            stop()
            return self.send('{"ok":true}')
        if u.path == "/api/halt":
            r = rover()
            state["msg"] = f"rover: {r.stop()}" if r else "rover not found"
            return self.send('{"ok":true}')
        if u.path == "/api/status":
            r = state["rec"]
            rs = {"distance": r["distance"], "n": r["n"], "skipped": r["skipped"],
                  "secs": int(time.time() - r["t0"])} if r else None
            return self.send(json.dumps({"rec": rs, "msg": state["msg"], "totals": totals()}))
        self.send("not found", "text/plain", 404)


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True


def _closing(*_):
    raise KeyboardInterrupt        # closing the terminal window counts as Ctrl+C, so the camera's WiFi still goes off


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, _closing)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, _closing)
    threading.Thread(target=loop, daemon=True).start()
    try:
        server = None
        for port in range(PORT, PORT + 10):      # another program may already be using the usual port
            try:
                server = Server(("127.0.0.1", port), H)
                break
            except OSError:
                continue
        if server is None:
            sys.exit("Could not start the capture page: another program is in the way. Close other terminals and try again.")
        print(f"Camera ready. Open http://127.0.0.1:{port} in your browser. Press Ctrl+C here when you have finished.", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop()
        if ROVER_IP:
            camera_wifi_off(ROVER_IP)
