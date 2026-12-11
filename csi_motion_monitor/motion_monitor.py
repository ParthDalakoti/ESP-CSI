#!/usr/bin/env python3
"""
CSI Motion Monitor (mesh version)
---------------------------------
Reads the boards running apps/csi_mesh_node. Every board both sends and
receives, so every pair of boards forms a "beam" (path) across the room.
If the router is configured, each board also has a beam to the router.

Motion is detected per beam from how much the Wi-Fi channel fluctuates.
Live dashboard: http://localhost:8000

Usage:
    python motion_monitor.py                 # auto-detect all ESP boards
    python motion_monitor.py -s 2.0          # more sensitive

Optional nodes.json next to this file gives boards friendly names and
positions on the room map (x, y in metres):
    {"a4:f0:0f:74:c9:30": {"name": "Door wall", "x": 0, "y": 2},
     "router":            {"name": "Airtel router", "x": 2, "y": 0}}
"""
import argparse
import csv
import glob
import json
import math
import os
import struct
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

WINDOW = 25            # packets per window (~0.5 s at 50 packets/s)
CAL_SECONDS = 10       # keep the room still this long while it learns the baseline
HOLD_SECONDS = 1.5     # keep "motion" on this long after the last trigger
HISTORY = 300          # graph points kept per beam
HERE = os.path.dirname(os.path.abspath(__file__))


# --------------------------------------------------------------------- links

class Link:
    """One direction of one beam: packets from `src` heard by `rx`."""

    def __init__(self, rx, src, kind, sensitivity):
        self.rx, self.src, self.kind = rx, src, kind
        self.sensitivity = sensitivity
        self.lock = threading.Lock()
        self.frames = deque(maxlen=WINDOW)
        self.metric = 0.0
        self.rssi = None
        self.count = 0
        self.rate = 0.0
        self._rate_n, self._rate_t = 0, time.time()
        self.last_seen = 0.0
        self.threshold = None
        self.cal_values = []
        self.cal_start = None

    def recalibrate(self):
        with self.lock:
            self.threshold, self.cal_values, self.cal_start = None, [], None

    def add(self, rssi, amps):
        now = time.time()
        with self.lock:
            self.rssi, self.last_seen = rssi, now
            self.frames.append(amps)
            self.count += 1
            self._rate_n += 1
            if now - self._rate_t >= 1.0:
                self.rate = self._rate_n / (now - self._rate_t)
                self._rate_n, self._rate_t = 0, now
            if self.count % 5 or len(self.frames) < WINDOW // 2:
                return
            m = self._metric()
            if m is None:
                return
            self.metric = m
            if self.threshold is None:
                if self.cal_start is None:
                    self.cal_start = now
                self.cal_values.append(m)
                if now - self.cal_start >= CAL_SECONDS and len(self.cal_values) > 10:
                    vals = sorted(self.cal_values)
                    p90 = vals[int(len(vals) * 0.9)]
                    self.threshold = p90 * (1 + 0.5 / self.sensitivity)

    def _metric(self):
        """Average (std / mean) of each subcarrier's amplitude over the window, in %."""
        n = len(self.frames)
        cvs = []
        for sc in range(64):
            col = [f[sc] for f in self.frames]
            mean = sum(col) / n
            if mean < 2.0:          # unused / guard subcarriers
                continue
            var = sum((x - mean) ** 2 for x in col) / n
            cvs.append(math.sqrt(var) / mean)
        return (sum(cvs) / len(cvs)) * 100 if cvs else None

    def ratio(self):
        """metric / threshold, so 1.0 means 'at the motion line'. None while calibrating."""
        with self.lock:
            if not self.threshold or time.time() - self.last_seen > 3:
                return None
            return self.metric / self.threshold

    def cal_left(self):
        with self.lock:
            if self.threshold is not None or self.cal_start is None:
                return None
            return max(0.0, CAL_SECONDS - (time.time() - self.cal_start))


class Path:
    """A beam between two boards (both directions combined), or board <-> router."""

    def __init__(self, key, a, b, kind):
        self.key, self.a, self.b, self.kind = key, a, b, kind
        self.links = []
        self.history = deque(maxlen=HISTORY)
        self.last_motion = 0.0
        self.status = "calibrating"
        self.value = 0.0

    def update(self, now):
        ratios = [r for r in (l.ratio() for l in self.links) if r is not None]
        alive = any(now - l.last_seen < 3 for l in self.links)
        if not alive:
            self.status = "offline"
            return
        if not ratios:
            self.status = "calibrating"
            return
        # Both directions cross the same air, so real movement raises both.
        # The lower one stops noise in a single direction from triggering.
        self.value = min(ratios)
        if self.value > 1.0:
            self.last_motion = now
        self.status = "motion" if now - self.last_motion < HOLD_SECONDS else "still"
        self.history.append(round(self.value, 3))


# --------------------------------------------------------------------- state

class Mesh:
    def __init__(self, sensitivity):
        self.sensitivity = sensitivity
        self.lock = threading.Lock()
        self.nodes = {}       # mac -> info dict
        self.links = {}       # (rx, src) -> Link
        self.paths = {}       # key -> Path
        self.config = self._load_config()

    @staticmethod
    def _load_config():
        path = os.path.join(HERE, "nodes.json")
        if os.path.exists(path):
            with open(path) as f:
                return {k.lower(): v for k, v in json.load(f).items()}
        return {}

    def set_node(self, mac, port, chip, channel, router, lines, dropped):
        with self.lock:
            n = self.nodes.setdefault(mac, {"mac": mac})
            n.update(port=port, chip=chip, channel=channel, router=router,
                     lines_per_s=lines / 2, dropped=dropped, last_seen=time.time())

    def add_csi(self, rx, src, kind, rssi, amps):
        key = (rx, src)
        link = self.links.get(key)
        if link is None:
            with self.lock:
                link = self.links.get(key)
                if link is None:
                    link = Link(rx, src, kind, self.sensitivity)
                    self.links[key] = link
                    if kind == "R":
                        pkey, a, b = f"router|{rx}", "router", rx
                    else:
                        a, b = sorted((rx, src))
                        pkey = f"{a}|{b}"
                    path = self.paths.get(pkey)
                    if path is None:
                        path = Path(pkey, a, b, "router" if kind == "R" else "peer")
                        self.paths[pkey] = path
                    path.links.append(link)
        link.add(rssi, amps)

    def recalibrate(self):
        for l in list(self.links.values()):
            l.recalibrate()

    def tick(self):
        now = time.time()
        for p in list(self.paths.values()):
            p.update(now)

    def room_status(self):
        st = [p.status for p in self.paths.values()]
        if "motion" in st:
            return "motion"
        if "calibrating" in st or not st:
            return "calibrating"
        if all(s == "offline" for s in st):
            return "offline"
        return "still"

    def _label(self, mac):
        if mac == "router":
            return self.config.get("router", {}).get("name", "Router")
        cfg = self.config.get(mac, {})
        if "name" in cfg:
            return cfg["name"]
        chip = self.nodes.get(mac, {}).get("chip", "?").upper().replace("ESP32S3", "ESP32-S3")
        return f"{chip} …{mac[-5:]}"

    def snapshot(self):
        with self.lock:
            nodes = []
            for mac, n in sorted(self.nodes.items()):
                cfg = self.config.get(mac, {})
                nodes.append({**n, "label": self._label(mac),
                              "online": time.time() - n["last_seen"] < 5,
                              "x": cfg.get("x"), "y": cfg.get("y")})
            if any(p.kind == "router" for p in self.paths.values()):
                cfg = self.config.get("router", {})
                nodes.append({"mac": "router", "label": self._label("router"), "chip": "router",
                              "online": True, "x": cfg.get("x"), "y": cfg.get("y")})
            channels = {n["channel"] for n in self.nodes.values()}
        paths = []
        for p in sorted(self.paths.values(), key=lambda p: p.key):
            cal = [c for c in (l.cal_left() for l in p.links) if c is not None]
            paths.append({
                "key": p.key, "a": p.a, "b": p.b, "kind": p.kind,
                "label": f"{self._label(p.a)} ↔ {self._label(p.b)}",
                "status": p.status, "value": round(p.value, 3),
                "cal_left": round(max(cal), 1) if cal else None,
                "rssi": [l.rssi for l in p.links],
                "rate": round(sum(l.rate for l in p.links), 1),
                "history": list(p.history),
            })
        warn = None
        if len(channels) > 1:
            warn = f"Boards are on different Wi-Fi channels {sorted(channels)}; they can't hear each other."
        return {"room": self.room_status(), "nodes": nodes, "paths": paths, "warning": warn}


# -------------------------------------------------------------- serial input

def reader(port, baud, mesh):
    self_mac = None
    while True:
        try:
            with serial.Serial(port, baud, timeout=1) as ser:
                while True:
                    raw = ser.readline()
                    if not raw:
                        continue
                    line = raw.decode(errors="ignore").strip()
                    if line.startswith("CSIA,") and self_mac:
                        parts = line.split(",")
                        if len(parts) != 7 or len(parts[6]) != 256:
                            continue
                        try:
                            amps = [v / 8 for v in struct.unpack(">64H", bytes.fromhex(parts[6]))]
                            mesh.add_csi(self_mac, parts[1].lower(), parts[2], int(parts[4]), amps)
                        except ValueError:
                            continue
                    elif line.startswith("SELF,"):
                        parts = line.split(",")
                        if len(parts) == 7:
                            self_mac = parts[1].lower()
                            mesh.set_node(self_mac, port, parts[2], int(parts[3]),
                                          parts[4] == "1", int(parts[5]), int(parts[6]))
        except (serial.SerialException, OSError):
            time.sleep(2)


class EventLog:
    def __init__(self, path):
        new = not os.path.exists(path)
        self.f = open(path, "a", newline="")
        self.w = csv.writer(self.f)
        if new:
            self.w.writerow(["time", "event", "beams"])
        self.state = False

    def update(self, mesh):
        beams = [p.key for p in mesh.paths.values() if p.status == "motion"]
        if bool(beams) != self.state:
            self.state = bool(beams)
            self.w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"),
                             "motion_start" if beams else "motion_end", " ".join(beams)])
            self.f.flush()


# --------------------------------------------------------------------- web

def make_handler(mesh, html):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self._send(200, "text/html; charset=utf-8", html)
            elif self.path == "/state":
                self._send(200, "application/json", json.dumps(mesh.snapshot()).encode())
            else:
                self._send(404, "text/plain", b"not found")

        def do_POST(self):
            if self.path == "/recalibrate":
                mesh.recalibrate()
                self._send(200, "application/json", b'{"ok":true}')
            else:
                self._send(404, "text/plain", b"not found")
    return Handler


def main():
    ap = argparse.ArgumentParser(description="Wi-Fi CSI mesh motion monitor")
    ap.add_argument("-p", "--port", action="append", help="serial port (repeat). Default: all ESP boards")
    ap.add_argument("-b", "--baud", type=int, default=921600)
    ap.add_argument("-s", "--sensitivity", type=float, default=1.0,
                    help="1.0 normal, 2.0 more sensitive, 0.5 less sensitive")
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--log", default="motion_log.csv")
    args = ap.parse_args()

    ports = args.port or sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/cu.usbserial*")
                                + glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    if not ports:
        raise SystemExit("No boards found. Plug them in or pass -p PORT.")

    mesh = Mesh(args.sensitivity)
    for p in ports:
        threading.Thread(target=reader, args=(p, args.baud, mesh), daemon=True).start()

    log = EventLog(args.log)

    def loop():
        while True:
            mesh.tick()
            log.update(mesh)
            time.sleep(0.1)
    threading.Thread(target=loop, daemon=True).start()

    with open(os.path.join(HERE, "dashboard.html"), "rb") as f:
        html = f.read()
    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), make_handler(mesh, html))
    print(f"Ports: {', '.join(ports)}")
    print(f"Dashboard: http://localhost:{args.http_port}")
    print(f"Keep the room still for {CAL_SECONDS} s while it calibrates. Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
