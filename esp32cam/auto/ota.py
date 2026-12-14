#!/usr/bin/env python3
"""Build the ESP32-CAM firmware and install it over WiFi (no USB).

    python3 auto/ota.py                 # build + upload to the camera
    python3 auto/ota.py --ip 1.2.3.4    # camera somewhere else
    python3 auto/ota.py --no-build      # upload the last build

The password comes from src/ota_secret.h (git-ignored). If the camera's update
password itself is being changed, pass --old-password-file with the previous
header so the upload authenticates with the old one.
"""
import argparse, os, re, socket, subprocess, sys, time, urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # esp32cam/
PIO = os.path.expanduser("~/.platformio/penv/bin/pio")
PY = os.path.expanduser("~/.platformio/penv/bin/python")
ESPOTA = os.path.expanduser("~/.platformio/packages/framework-arduinoespressif32/tools/espota.py")
FIRMWARE = os.path.join(ROOT, ".pio/build/esp32cam/firmware.bin")


def password(header):
    m = re.search(r'OTA_PASSWORD\s+"([^"]+)"', open(header).read())
    if not m:
        sys.exit(f"no OTA_PASSWORD in {header}")
    return m.group(1)


def local_ip_towards(ip):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.connect((ip, 3232))
    return s.getsockname()[0]


def wait_online(ip, timeout=60):
    t = time.time()
    while time.time() - t < timeout:
        try:
            return urllib.request.urlopen(f"http://{ip}/pause", timeout=2).read().decode()
        except Exception:
            time.sleep(2)
    return None


def build():
    r = subprocess.run([PIO, "run", "-e", "esp32cam"], cwd=ROOT, capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("build failed:\n" + r.stdout[-3000:] + r.stderr[-2000:])
    print("build ok,", os.path.getsize(FIRMWARE), "bytes")


def upload(ip, pw, tries=3):
    host = local_ip_towards(ip)
    for k in range(1, tries + 1):
        # progress output goes to a file: a full pipe would stall espota
        log = os.path.join(ROOT, ".pio", "ota_last.log")
        with open(log, "w") as f:
            r = subprocess.run([PY, ESPOTA, "-i", ip, "-I", host, "-p", "3232", "-P", "3233",
                                "-a", pw, "-t", "30", "-f", FIRMWARE, "-r"], stdout=f, stderr=subprocess.STDOUT)
        if r.returncode == 0:
            print(f"upload ok (attempt {k})")
            return True
        print(f"upload attempt {k} failed, see {log}")
        time.sleep(3)
    return False


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", default="192.168.68.58")
    ap.add_argument("--no-build", action="store_true")
    ap.add_argument("--old-password-file", help="ota_secret.h holding the password the camera has now")
    a = ap.parse_args()
    if not a.no_build:
        build()
    pw = password(a.old_password_file or os.path.join(ROOT, "src", "ota_secret.h"))
    if not upload(a.ip, pw):
        sys.exit("OTA upload failed")
    state = wait_online(a.ip)
    if state is None:
        sys.exit("camera did not come back online within 60 s")
    print("camera back online:", state)
