#!/usr/bin/env python3
"""Find and talk to the rover and the ESP32-CAM over WiFi.

Both boards get their address from the router (DHCP), so it can change after a
restart. Last known addresses are cached in auto/.devices.json; if a board does
not answer there, the local /24 network is scanned for it.

    python3 auto/devices.py            # find both, print addresses and state
    python3 auto/devices.py --stop     # stop the wheels and pause the camera

Safety: Camera.__init__ never unpauses anything. Rover.stop() is called on exit
from every script that moves the rover (see safe_session()).
"""
import argparse, concurrent.futures as cf, contextlib, json, os, socket, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, ".devices.json")


def http(url, timeout=4.0, raw=False):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        body = r.read()
        return (body, dict(r.headers)) if raw else body.decode(errors="replace")


def local_prefix():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.168.1.1", 80))
        ip = s.getsockname()[0]
    finally:
        s.close()
    return ip.rsplit(".", 1)[0]


def is_camera(ip):
    try:
        return '"paused"' in http(f"http://{ip}/pause", timeout=2)
    except Exception:
        return False


def is_rover(ip):
    try:
        return http(f"http://{ip}/status", timeout=2).strip().isupper() and not is_camera(ip) \
            and "Rover" in http(f"http://{ip}/", timeout=3)
    except Exception:
        return False


def scan(check):
    prefix = local_prefix()
    with cf.ThreadPoolExecutor(64) as ex:
        ips = [f"{prefix}.{i}" for i in range(2, 255)]
        for ip, ok in zip(ips, ex.map(check, ips)):
            if ok:
                return ip
    return None


def _cache():
    try:
        return json.load(open(CACHE))
    except Exception:
        return {}


NAMES = {"camera": "rover-cam.local", "rover": "rover.local"}   # set by the firmware (mDNS)


def by_name(kind, check):
    """Both boards announce a fixed name; ask for it before scanning the network."""
    try:
        ip = socket.gethostbyname(NAMES[kind])
    except OSError:
        return None
    return ip if check(ip) else None


def find(kind):
    check = is_camera if kind == "camera" else is_rover
    c = _cache()
    ip = c.get(kind)
    if ip and check(ip):
        return ip
    ip = by_name(kind, check) or scan(check)
    if not ip:
        raise RuntimeError(f"{kind} not found on the network (is it powered and on WiFi?)")
    c[kind] = ip
    json.dump(c, open(CACHE, "w"), indent=1)
    return ip


class Camera:
    def __init__(self, ip=None):
        self.ip = ip or find("camera")

    def pause(self, on=True):
        return json.loads(http(f"http://{self.ip}/pause?on={1 if on else 0}"))["paused"]

    def paused(self):
        return json.loads(http(f"http://{self.ip}/pause"))["paused"]

    def capture(self, tries=3):
        """One fresh 320x240 JPEG. Returns (jpeg_bytes, camera_uptime_ms)."""
        for i in range(tries):
            try:
                body, h = http(f"http://{self.ip}/capture", timeout=8, raw=True)
                if body[:2] == b"\xff\xd8":
                    return body, int(h.get("X-Uptime-Ms", 0))
            except Exception:
                if i == tries - 1:
                    raise
            time.sleep(0.3)
        raise RuntimeError("camera returned no JPEG")

    def detection(self):
        return json.loads(http(f"http://{self.ip}/detection", timeout=6))


class Rover:
    """HTTP control. These commands work even while the rover is PAUSED;
    pause only blocks the camera's serial commands."""
    PULSE_MS = 520  # one TURN_LEFT/TURN_RIGHT from the web: a forward curve then a backward curve (rover firmware, 2026-12-21)

    def __init__(self, ip=None):
        self.ip = ip or find("rover")

    def cmd(self, action):
        return http(f"http://{self.ip}/cmd?action={action}", timeout=5).strip()

    def stop(self):
        return self.cmd("STOP")

    def status(self):
        return http(f"http://{self.ip}/status").strip()

    def tof(self):
        """Distance straight ahead in cm (newest reading, refreshed every 2 s), or None."""
        try:
            line = http(f"http://{self.ip}/tof", timeout=4).strip().split("\n")[0]
            return int(line.split()[0])
        except Exception:
            return None

    def turn(self, direction="RIGHT", pulses=1, gap=0.05):
        """Turn without travelling: each pulse is a forward curve then a backward curve, and stops by itself.
        (The rover no longer spins on the spot: that pulled the battery down and restarted the boards.)"""
        for _ in range(pulses):
            self.cmd(f"TURN_{direction}")
            time.sleep(gap)


@contextlib.contextmanager
def safe_session():
    """Camera paused + rover stopped on entry and on any exit (incl. Ctrl-C)."""
    cam, rov = Camera(), Rover()
    cam.pause(True)
    rov.stop()
    try:
        yield cam, rov
    finally:
        for f in (rov.stop, lambda: cam.pause(True)):
            with contextlib.suppress(Exception):
                f()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stop", action="store_true", help="stop wheels and pause camera")
    a = ap.parse_args()
    cam, rov = Camera(), Rover()
    if a.stop:
        rov.stop(); cam.pause(True)
    print(f"camera {cam.ip}  paused={cam.paused()}")
    print(f"rover  {rov.ip}  status={rov.status()}")
