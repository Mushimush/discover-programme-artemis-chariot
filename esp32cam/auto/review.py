#!/usr/bin/env python3
"""Review page for the auto-labels: a local web page, one photo at a time.

    python3 auto/review.py            # then open http://127.0.0.1:8766
    python3 auto/review.py --spot 0.05  # also show 5% of auto-accepted labels as a spot check

Shows every photo labelled "review" by auto/label.py, plus a random spot-check
sample of the automatic "rocket" labels. For each photo:
    R or Enter  rocket, the box is right
    N           no rocket in this photo
    drag        draw the correct box (then R to accept it)
    S           skip for now      B  back one
Answers are saved straight into data/sessions/<id>/labels.json with
"reviewed": true, which auto/label.py never overwrites. Spot-check results
are counted so the auto-label error rate can be reported.
"""
import argparse, http.server, json, os, random, socketserver, urllib.parse

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SESSIONS = os.path.join(ROOT, "data", "sessions")
PORT = 8766


def load_queue(spot):
    q, rnd = [], random.Random(7)
    for sid in sorted(os.listdir(SESSIONS)):
        p = os.path.join(SESSIONS, sid, "labels.json")
        if not os.path.exists(p):
            continue
        for f, v in sorted(json.load(open(p)).items()):
            if v.get("reviewed"):
                continue
            if v["status"] == "review":
                q.append((sid, f, "review"))
            elif v["status"] == "rocket" and rnd.random() < spot:
                q.append((sid, f, "spot"))
    q.sort(key=lambda t: t[2] != "review")  # disagreements first
    return q


PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>Label review</title><style>
body{font:15px system-ui,sans-serif;margin:20px;background:#111;color:#eee}
#wrap{position:relative;width:640px;height:480px;user-select:none}
#im{width:640px;height:480px;display:block;border-radius:6px}
#box,#draw{position:absolute;border:3px solid #3f3;pointer-events:none}#draw{border-color:#fd3;border-style:dashed}
button{font:inherit;padding:10px 18px;border-radius:6px;border:1px solid #555;background:#2a2a2a;color:#eee;cursor:pointer;margin-right:6px}
#yes{background:#1a8a3a}#no{background:#a33}
.info{color:#aaa;margin:8px 0}#prog{font-weight:600;font-size:17px}
</style></head><body>
<div id="prog"></div><div class="info" id="info"></div>
<div id="wrap"><img id="im" draggable="false"><div id="box"></div><div id="draw" hidden></div></div>
<p><button id="yes">✓ Rocket, box OK (R)</button><button id="no">✗ No rocket (N)</button>
<button id="skip">Skip (S)</button><button id="back">Back (B)</button></p>
<p class="info">Box wrong? Drag a new box around the rocket on the photo, then press R.
Box should hug the whole rocket: nose cap to the green base, both side thrusters.</p>
<script>
let cur=null,newbox=null,start=null;const K=2;
const im=document.getElementById('im'),bx=document.getElementById('box'),dr=document.getElementById('draw');
function place(el,b){if(!b){el.hidden=true;return}el.hidden=false;el.style.left=b[0]*K+'px';el.style.top=b[1]*K+'px';
 el.style.width=(b[2]-b[0])*K+'px';el.style.height=(b[3]-b[1])*K+'px'}
async function load(r){const s=await (await fetch('/api/'+(r||'next'))).json();cur=s.item;newbox=null;dr.hidden=true;
 document.getElementById('prog').textContent=s.done+' done, '+s.left+' left'+(s.spot_n?` | spot check: ${s.spot_bad}/${s.spot_n} auto labels wrong`:'');
 if(!cur){document.getElementById('info').textContent='All done. You can close this page.';im.src='';bx.hidden=true;return}
 im.src='/img/'+cur.sid+'/'+cur.file;place(bx,cur.box);
 document.getElementById('info').textContent=(cur.kind=='spot'?'SPOT CHECK of an automatic label. ':'')+
  `${cur.sid} | ${cur.why||''} | text ${cur.text} image ${cur.image}`}
async function answer(a){if(!cur)return;await fetch('/api/answer',{method:'POST',body:JSON.stringify({sid:cur.sid,file:cur.file,
 kind:cur.kind,answer:a,box:newbox||cur.box})});load()}
function xy(e){const r=im.getBoundingClientRect();return[Math.max(0,Math.min(320,(e.clientX-r.left)/K)),Math.max(0,Math.min(240,(e.clientY-r.top)/K))]}
im.parentElement.onmousedown=e=>{start=xy(e)};
window.onmousemove=e=>{if(!start)return;const p=xy(e);newbox=[Math.min(start[0],p[0]),Math.min(start[1],p[1]),Math.max(start[0],p[0]),Math.max(start[1],p[1])].map(v=>Math.round(v));place(dr,newbox)};
window.onmouseup=()=>{if(start&&newbox&&(newbox[2]-newbox[0]<4||newbox[3]-newbox[1]<4)){newbox=null;dr.hidden=true}start=null};
document.getElementById('yes').onclick=()=>answer('rocket');document.getElementById('no').onclick=()=>answer('none');
document.getElementById('skip').onclick=()=>load('skip');document.getElementById('back').onclick=()=>load('back');
document.onkeydown=e=>{const k=e.key.toLowerCase();if(k=='r'||k=='enter')answer('rocket');else if(k=='n')answer('none');
 else if(k=='s')load('skip');else if(k=='b')load('back')};
load('current');
</script></body></html>"""


class State:
    def __init__(self, spot):
        self.q = load_queue(spot)
        self.i = 0
        self.done = 0
        self.spot_n = self.spot_bad = 0

    def item(self):
        if self.i >= len(self.q):
            return None
        sid, f, kind = self.q[self.i]
        v = json.load(open(os.path.join(SESSIONS, sid, "labels.json")))[f]
        return {"sid": sid, "file": f, "kind": kind, "box": v.get("box") or v.get("cand"),
                "why": v.get("why", ""), "text": v.get("text"), "image": v.get("image")}

    def status(self):
        return {"item": self.item(), "done": self.done, "left": max(0, len(self.q) - self.i),
                "spot_n": self.spot_n, "spot_bad": self.spot_bad}


class H(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, ctype="application/json", code=200):
        body = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        p = urllib.parse.unquote(urllib.parse.urlparse(self.path).path)
        S = self.server.state
        if p == "/":
            return self.send(PAGE, "text/html; charset=utf-8")
        if p.startswith("/img/"):
            sid, f = p[5:].split("/", 1)
            fp = os.path.realpath(os.path.join(SESSIONS, sid, f))
            if not fp.startswith(os.path.realpath(SESSIONS) + os.sep) or not fp.endswith(".jpg"):
                return self.send("no", "text/plain", 404)
            return self.send(open(fp, "rb").read(), "image/jpeg")
        if p == "/api/skip":
            S.i += 1
        elif p == "/api/back":
            S.i = max(0, S.i - 1)
        return self.send(json.dumps(S.status()))

    def do_POST(self):
        S = self.server.state
        a = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        path = os.path.join(SESSIONS, a["sid"], "labels.json")
        labels = json.load(open(path))
        v = labels[a["file"]]
        if a["kind"] == "spot":
            S.spot_n += 1
            S.spot_bad += a["answer"] != "rocket" or a["box"] != v.get("box")
        v.update(status=a["answer"], box=a["box"] if a["answer"] == "rocket" else None,
                 reviewed=True, why="reviewed by hand")
        json.dump(labels, open(path, "w"), indent=1)
        S.done += 1
        S.i += 1
        self.send(json.dumps({"ok": True}))


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--spot", type=float, default=0.05, help="fraction of automatic rocket labels to spot-check")
    a = ap.parse_args()
    srv = Server(("127.0.0.1", PORT), H)
    srv.state = State(a.spot)
    print(f"{len(srv.state.q)} photos to review. Open http://127.0.0.1:{PORT}", flush=True)
    srv.serve_forever()
