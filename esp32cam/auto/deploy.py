#!/usr/bin/env python3
"""Install a downloaded Edge Impulse Arduino library into the camera firmware and
send it to the camera over WiFi.

    python3 auto/deploy.py data/models/v1.zip --label rocket --rocket
    python3 auto/deploy.py data/models/v1.zip --label rocket --rocket --no-upload   # build only

Steps: unzip into lib/ (replacing an older copy of the same library), point the
#include in src/main.cpp at it, rewrite TARGET_LABEL / TARGET_IS_ROCKET in
src/target_config.h (CAM_ROTATE_180 and anything else there is kept), record the
model in data/models/deployed.json, then auto/ota.py builds and uploads.
Other model libraries stay in lib/; PlatformIO only compiles the one included.
"""
import argparse, json, os, re, shutil, subprocess, sys, tempfile, time, zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAIN = os.path.join(ROOT, "src", "main.cpp")
CFG = os.path.join(ROOT, "src", "target_config.h")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("zip")
    ap.add_argument("--label", required=True, help="label name in the model, e.g. rocket")
    ap.add_argument("--rocket", action="store_true", help="use rocket_verifier.h (else tin_verifier.h)")
    ap.add_argument("--no-upload", action="store_true")
    ap.add_argument("--ip", help="camera address (default: found automatically)")
    a = ap.parse_args()

    z = zipfile.ZipFile(a.zip)
    top = {n.split("/")[0] for n in z.namelist() if "/" in n}
    if len(top) != 1:
        sys.exit(f"unexpected zip layout: {top}")
    lib = top.pop()
    header = f"{lib}.h"
    if f"{lib}/src/{header}" not in z.namelist():
        sys.exit(f"{header} not found in the zip")
    dest = os.path.join(ROOT, "lib", lib)
    with tempfile.TemporaryDirectory() as t:
        for m in z.namelist():              # refuse paths that would escape the folder
            if m.startswith("/") or ".." in m.split("/"):
                sys.exit(f"unsafe path in zip: {m}")
        z.extractall(t)
        if os.path.exists(dest):
            shutil.rmtree(dest)
        shutil.move(os.path.join(t, lib), dest)
    print(f"library -> lib/{lib}")

    src = open(MAIN).read()
    new, n = re.subn(r"#include <[^>]*_inferencing\.h>", f"#include <{header}>", src, count=1)
    if n != 1:
        sys.exit("no '#include <..._inferencing.h>' line found in main.cpp")
    open(MAIN, "w").write(new)

    cfg = open(CFG).read()
    cfg = re.sub(r'#define TARGET_LABEL\s+"[^"]*"', f'#define TARGET_LABEL      "{a.label}"', cfg)
    cfg = re.sub(r"#define TARGET_IS_ROCKET\s+\d", f"#define TARGET_IS_ROCKET  {1 if a.rocket else 0}", cfg)
    open(CFG, "w").write(cfg)
    print(f'main.cpp includes <{header}>; TARGET_LABEL "{a.label}", rocket verifier {"on" if a.rocket else "off"}')

    json.dump({"zip": os.path.relpath(a.zip, ROOT), "library": lib, "label": a.label, "rocket": a.rocket,
               "time": time.strftime("%Y-%m-%d %H:%M:%S")},
              open(os.path.join(ROOT, "data", "models", "deployed.json"), "w"), indent=1)

    cmd = [sys.executable, os.path.join(ROOT, "auto", "ota.py")]
    if a.ip:
        cmd += ["--ip", a.ip]
    if a.no_upload:
        r = subprocess.run([os.path.expanduser("~/.platformio/penv/bin/pio"), "run"], cwd=ROOT,
                           capture_output=True, text=True)
        print(r.stdout[-1500:] if r.returncode else "build ok")
        sys.exit(r.returncode)
    sys.exit(subprocess.call(cmd))


if __name__ == "__main__":
    main()
