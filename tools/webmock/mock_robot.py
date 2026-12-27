"""Mock of the robot's HTTP API so the phone web app (main/web/index.html) can
be opened and exercised on a PC without the robot:

    python tools/webmock/mock_robot.py [port]      then open http://localhost:8765/

It serves the real index.html and answers the /api/... calls with a small
kinematic robot, enough to check layout, buttons and the telemetry rendering.
"""
import json
import math
import os
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
INDEX = os.path.join(HERE, "..", "..", "main", "web", "index.html")

S = dict(mode=0, armed=0, v=0.0, w=0.0, x=0.0, y=0.0, hdg=0.0, odo=0.0, assist=1, scale=0.6, fault="ok",
         say="Hi! I'm Pip.", say_seq=1, tset=0, wp=[], t=time.time(), cmd_t=0.0, log=[])
SAY = ["Break time!", "You drive!", "Let's explore!", "I'll follow you!", "On my way!"]


def step():
    now = time.time()
    dt = min(0.2, now - S["t"])
    S["t"] = now
    v, w = S["v"], S["w"]
    if not S["armed"] or S["mode"] == 0 or (S["mode"] == 1 and now - S["cmd_t"] > 0.4):
        v = w = 0.0
    if S["mode"] == 2 and S["armed"]:
        v, w = 0.45, 0.25 * math.sin(now * 0.7)
    S["cur_v"], S["cur_w"] = v * 0.6 * S["scale"], w * 0.55
    mps = S["cur_v"] * 0.345
    S["hdg"] = (S["hdg"] - S["cur_w"] * 534 * dt) % 360
    S["x"] += mps * dt * math.sin(math.radians(S["hdg"]))
    S["y"] += mps * dt * math.cos(math.radians(S["hdg"]))
    S["odo"] += abs(mps) * dt
    return mps


def state():
    mps = step()
    t = time.time()
    fs = [int(60 + 50 * math.sin(t * 0.4 + i * 0.5)) for i in range(16)]
    blocked = min(fs[5:11]) < 12
    acts = ["stopped", "driving", "driving", "tracking", "driving"]
    return {
        "mode": S["mode"], "act": acts[S["mode"]] if S["armed"] else "stopped",
        "note": ["idle", "manual", "exploring", "following", "going to a place"][S["mode"]] if S["armed"] else ("idle" if S["mode"] == 0 else "not armed"),
        "armed": S["armed"], "fault": S["fault"], "backend": "sim", "sim": 1, "drv_ok": 1, "assist": S["assist"],
        "scale": S["scale"], "v": round(S.get("cur_v", 0), 2), "w": round(S.get("cur_w", 0), 2), "mps": round(mps, 2), "tilt": 2,
        "bat": {"v": 3.92, "pct": 72, "present": 1, "low": 0},
        "pose": {"x": round(S["x"], 1), "y": round(S["y"], 1), "hdg": round(S["hdg"]), "ok": 1, "hok": 1, "sim": 1, "odo": round(S["odo"], 1)},
        "gps": {"state": "3D", "sats": 14, "lat": 0.0, "lon": 0.0, "acc": 1.8, "fix": 1},
        "vis": {"ok": 1 if S["mode"] else 0, "conf": 0.82, "free": min(fs[5:11]) / 100, "dir": round(0.5 * math.sin(t * 0.3), 2),
                "blocked": int(blocked), "fps": 20, "ms": 6.5, "luma": 118, "yaw": 0, "exp": 0.0, "moving": 1,
                "tset": S["tset"], "tfound": S["tset"], "tx": round(0.4 * math.sin(t), 2), "ty": 0.1, "tsize": 0.05,
                "trgb": [240, 120, 20], "fs": fs},
        "wp": {"n": len(S["wp"]), "i": 0, "d": 12.3, "pts": S["wp"]},
        "say": S["say"], "say_seq": S["say_seq"], "gaze": 0.1, "up": int(t) % 100000, "heap": 99000, "clients": 1, "sfps": 0, "hd": S.get("hd", 0), "rssi": -52,
    }


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path == "/":
            self._send(200, "text/html; charset=utf-8", open(INDEX, "rb").read())
            return
        if u.path == "/api/state":
            self._send(200, "application/json", json.dumps(state()).encode())
            return
        if u.path == "/api/log":  # test helper: which calls the page made
            self._send(200, "application/json", json.dumps(S["log"][-40:]).encode())
            return
        if u.path.startswith("/api/"):
            S["log"].append(self.path)
            if u.path == "/api/drive":
                S["v"], S["w"], S["cmd_t"] = float(q.get("v", 0)), float(q.get("w", 0)), time.time()
            elif u.path == "/api/mode":
                S["mode"] = int(float(q.get("m", 0)))
                S["say"], S["say_seq"] = SAY[S["mode"]], S["say_seq"] + 1
            elif u.path == "/api/arm":
                S["armed"] = 1 if float(q.get("on", 0)) > 0.5 else 0
                S["fault"] = "ok"
            elif u.path == "/api/stop":
                S["armed"], S["mode"], S["v"], S["w"] = 0, 0, 0.0, 0.0
                S["say"], S["say_seq"] = "Stopped!", S["say_seq"] + 1
            elif u.path == "/api/set":
                if "assist" in q:
                    S["assist"] = 1 if float(q["assist"]) > 0.5 else 0
                if "hd" in q:
                    S["hd"] = 1 if float(q["hd"]) > 0.5 else 0
                if "speed" in q:
                    S["scale"] = max(0.1, min(1.0, float(q["speed"])))
            elif u.path == "/api/target":
                S["tset"] = 1 if "learn" in q else 0
            elif u.path == "/api/wp":
                if "mark" in q:
                    S["wp"].append([round(S["x"], 1), round(S["y"], 1)])
                else:
                    S["wp"] = []
            self._send(200, "application/json", b'{"ok":1}')
            return
        self._send(404, "text/plain", b"not found")


if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
    print("mock robot on http://localhost:%d/" % port, flush=True)
    ThreadingHTTPServer(("127.0.0.1", port), H).serve_forever()
