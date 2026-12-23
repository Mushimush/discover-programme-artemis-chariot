#!/usr/bin/env python3
"""Rover doctor: one command that says what is wrong and how to fix it.

    python3 tools/doctor.py                    # check the rover and the camera
    python3 tools/doctor.py --watch            # keep checking every 3 seconds
    python3 tools/doctor.py --rover rover-3    # a rover with its own name, or an IP address

It asks the rover board for its /health report and checks things in the order
problems should be fixed: power first, then WiFi, then sensors, then the
wire between the camera and the rover. The camera keeps its WiFi off, so it
is checked through the rover board. Fix the first FAIL and run it again.

Needs only Python 3, nothing to install. Your computer must be on the same
WiFi as the rover.
"""
import argparse, json, os, socket, sys, time, urllib.error, urllib.request

OK, INFO, WARN, FAIL = "OK", "INFO", "WARN", "FAIL"
CACHE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "esp32cam", "auto", ".devices.json")


def get(host, path, timeout=4):
    with urllib.request.urlopen(f"http://{host}{path}", timeout=timeout) as r:
        return r.read().decode(errors="replace")


def resolve(host):
    """Turn rover.local into its IP address once, up front. Asking by name on
    every request can add a 5 second wait on some computers."""
    name, _, port = host.partition(":")
    try:
        ip = socket.gethostbyname(name)
    except OSError:
        return None
    return ip + (":" + port if port else "")


def fetch_health(hosts):
    """Try each address in turn. Returns (host, health dict), (host, None) if a
    board answers but has no /health (old firmware), or (None, None)."""
    old = None
    for host in hosts:
        if not host:
            continue
        host = resolve(host)
        if not host:
            continue
        try:
            try:
                return host, json.loads(get(host, "/health"))
            except urllib.error.HTTPError:
                raise
            except Exception:                      # weak WiFi: one more try, with more time
                return host, json.loads(get(host, "/health", timeout=8))
        except urllib.error.HTTPError:
            old = old or host
        except Exception:
            try:
                get(host, "/", timeout=2)
                old = old or host
            except Exception:
                pass
    return old, None


def cached(kind):
    try:
        return json.load(open(CACHE)).get(kind)
    except Exception:
        return None


def minutes(seconds):
    return f"{seconds} s" if seconds < 120 else f"{seconds // 60} min"


def check_power(name, h, out):
    reason, up, boots = h.get("reset_reason", "?"), h.get("uptime_s", 0), h.get("boot_count", 0)
    if reason == "BROWNOUT":
        out.append((FAIL, f"{name} restarted because its 5 V supply dipped (brownout), {minutes(up)} ago",
                    "Charge the batteries. If they are full, check the 5 V wires to this board "
                    "are pushed in fully, then check the battery under load (see the battery test)."))
    elif reason in ("CRASH", "WATCHDOG", "WATCHDOG_INT", "WATCHDOG_TASK"):
        out.append((WARN, f"{name} restarted by itself ({reason}), {minutes(up)} ago",
                    "Usually a software fault. If it keeps happening, note what the rover was doing and tell your teacher."))
    else:
        out.append((OK, f"{name} power: last start was normal ({reason}), running for {minutes(up)}, start #{boots}", ""))


def check_wifi(name, h, out):
    rssi = h.get("wifi", {}).get("rssi", 0)
    drops = h.get("wifi", {}).get("disconnects", 0)
    if rssi < -80:
        out.append((FAIL, f"{name} WiFi signal is very weak ({rssi} dBm)", "Move the rover closer to the WiFi router."))
    elif rssi < -70:
        out.append((WARN, f"{name} WiFi signal is weak ({rssi} dBm)", "It works, but may drop out. Move closer to the router if it does."))
    else:
        out.append((OK, f"{name} WiFi signal is good ({rssi} dBm)" + (f", dropped {drops} time(s)" if drops else ""), ""))


def check_battery(h, out):
    b = h.get("battery", {})
    if not b.get("sense_fitted"):
        out.append((INFO, "No battery sensor fitted, so the battery cannot be checked from here",
                    "Measure the battery holder with a multimeter: 7.4 V or more is fine, below 6.6 V needs charging."))
        return
    if not b.get("present"):
        out.append((INFO, "Battery is switched off or not connected (rover is on USB power)", ""))
        return
    idle, low = b.get("volts_idle") or b.get("volts", 0), b.get("volts_min", 0)
    sag = idle - low
    if b.get("low") or idle < 6.4:
        out.append((FAIL, f"Battery is low: {idle:.2f} V. The rover refuses to drive.", "Recharge both cells."))
    elif sag > 1.0:
        out.append((WARN, f"Battery is {idle:.2f} V but dropped to {low:.2f} V when the motors ran",
                    "The cells are worn or a battery contact is loose. Try a freshly charged pair."))
    elif idle < 7.0:
        out.append((WARN, f"Battery is getting low: {idle:.2f} V", "Recharge soon."))
    else:
        out.append((OK, f"Battery {idle:.2f} V (lowest while driving {low:.2f} V)", ""))


def diagnose(rover_host, rover, cam_host, cam):
    out = []

    # ---- 1. Rover board ----
    if rover is None:
        if rover_host:
            out.append((FAIL, f"Rover answers at {rover_host} but has old firmware (no /health)",
                        "Upload the current esp32_dev_board firmware over USB."))
        else:
            out.append((FAIL, "Rover not found on the WiFi",
                        "Is the battery switch on? Count the blinks of the blue LED on the rover board: "
                        "1 = battery low, 2 = no WiFi (check the WiFi name and password). "
                        "No light at all = no power reaching the board."))
    else:
        out.append((OK, f"Rover found at {rover_host} (firmware built {rover.get('firmware')})", ""))
        check_power("Rover", rover, out)
        check_battery(rover, out)
        check_wifi("Rover", rover, out)
        tof = rover.get("tof", {})
        if tof.get("fitted") is False:
            out.append((WARN, "Distance sensor is switched off in the rover code (USE_TOF_SENSOR 0)",
                        "The rover drives, but does not stop for walls or obstacles. "
                        "Fit a sensor and set USE_TOF_SENSOR to 1 when you have one."))
        elif tof.get("ok"):
            out.append((OK, f"Distance sensor works ({tof.get('cm')} cm ahead)", ""))
        else:
            out.append((INFO, "No distance (ToF) sensor found. It is optional: the rover still finds the rocket with its camera, "
                              "but it does not stop for walls or obstacles.",
                        "If a sensor is fitted, check its 4 wires: VIN to 3.3V, GND to GND, SDA to SDA (21), "
                        "SCL to SCL (22). SDA and SCL swapped is the usual mistake."))

    # ---- 2. Camera board ----
    # The camera keeps its WiFi off unless someone asks for its pictures, so it is
    # judged through the rover board, which hears it over the wire.
    link = rover.get("cam_link", {}) if rover is not None else {}
    net = rover.get("cam_net", {}) if rover is not None else {}
    if rover is not None:
        if link.get("alive"):
            out.append((OK, "Camera is powered and talking to the rover over the wire", ""))
            if link.get("camera_reset_reason") == "BROWNOUT":
                out.append((WARN, "The camera's last restart was a power dip (brownout)",
                            "Check the camera's 5V and GND wires and the battery voltage (7.4 V or more)."))
        if net.get("wanted"):
            ip = net.get("ip", "-")
            out.append((INFO, "Camera WiFi is switched on" + (f" (camera at {ip})" if ip not in ("-", "", None) else ", still connecting"),
                        "It switches off again when the capture tool is closed."))
        else:
            out.append((INFO, "Camera WiFi is off. This is normal: it is only on while you capture training photos.", ""))
    if cam is not None:
        out.append((OK, f"Camera also answers on WiFi at {cam_host} (firmware built {cam.get('firmware')})", ""))
        check_power("Camera", cam, out)
        check_wifi("Camera", cam, out)
        c = cam.get("camera", {})
        if not c.get("ok"):
            out.append((FAIL, "Camera sensor did not start",
                        "Reseat the camera's flat ribbon cable: lift the black latch, push the ribbon in straight, close the latch."))
        elif c.get("capture_failures", 0) > 5:
            out.append((WARN, f"Camera sensor missed {c['capture_failures']} frames", "Reseat the ribbon cable if this number keeps growing."))
        else:
            out.append((OK, "Camera sensor works", ""))

    # ---- 3. The wire from camera to rover ----
    if rover is not None:
        link = rover.get("cam_link", {})
        good, bad, plain = link.get("good", 0), link.get("bad", 0), link.get("no_checksum", 0)
        wire = "Check the signal wire from camera pin IO14 to the S pin of io16 on the rover board, and that both boards share GND."
        if not link.get("alive"):
            out.append((FAIL, "Rover hears nothing from the camera",
                        "Check the camera's 5V and GND wires first: the camera needs a steady 5 V. Then: " + wire))
        elif good == 0 and plain > 0:
            out.append((WARN, "Camera link works, but the camera has older firmware (no checksums)", "Upload the current esp32cam firmware."))
        elif bad > 5 and bad > 0.05 * (good + bad):
            out.append((WARN, f"Camera link is noisy: {bad} damaged messages out of {good + bad}",
                        wire + " Keep it away from the motor wires."))
        else:
            missed = link.get("heartbeats_missed", 0)
            out.append((OK, f"Camera link works ({good} messages received, {bad} damaged)", ""))
        if link.get("alive") and rover.get("signal", {}).get("failed"):
            out.append((FAIL, "The rover's START and STOP signals are not reaching the camera",
                        "The same wire carries them: " + wire))

        # ---- 4. What it is doing right now ----
        st = rover.get("state", {})
        if st.get("watchdog_stops"):
            out.append((INFO, f"Safety stop triggered {st['watchdog_stops']} time(s): the wheels stopped because their controller went quiet", ""))
        run = rover.get("run", {})
        if run.get("active"):
            out.append((INFO, f"A run is going on ({run.get('seconds', 0)} s so far). Press STOP on the rover's page to end it.", ""))
        else:
            last = f" Last run: {run.get('result')}, {run.get('seconds', 0)} s." if run.get("result") else ""
            out.append((INFO, "Rover is waiting. Press START on its page to begin a run." + last, ""))
    return out


def report(results):
    for level, text, fix in results:
        print(f"  [{level:^4}] {text}")
        if fix and level in (WARN, FAIL, INFO):
            print(f"         -> {fix}")
    fails = [r for r in results if r[0] == FAIL]
    warns = [r for r in results if r[0] == WARN]
    print()
    if fails:
        print(f"Fix this first: {fails[0][1]}")
        print(f"  {fails[0][2]}")
    elif warns:
        print("Working, with warnings above.")
    else:
        print("Everything checks out.")
    return 1 if fails else 0


def run_once(a):
    name = a.rover if ("." in a.rover or ":" in a.rover) else a.rover + ".local"
    rover_host, rover = fetch_health([name, cached("rover")])
    net_ip = (rover or {}).get("cam_net", {}).get("ip")
    cam_host, cam = fetch_health([a.camera, net_ip if net_ip not in ("-", "", None) else None])
    print(f"Rover doctor  {time.strftime('%H:%M:%S')}")
    return report(diagnose(rover_host, rover, cam_host, cam))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rover", default="rover.local", help="rover name or IP address (default rover.local)")
    ap.add_argument("--camera", default=None, help="camera name or IP address; only needed while the camera's WiFi is switched on")
    ap.add_argument("--watch", action="store_true", help="repeat every 3 seconds until Ctrl-C")
    a = ap.parse_args()
    if not a.watch:
        sys.exit(run_once(a))
    try:
        while True:
            run_once(a)
            print("-" * 60)
            time.sleep(3)
    except KeyboardInterrupt:
        pass
