#!/usr/bin/env python3
"""
The Living Map - serveur de l'Outside Network Area (PC).

Role :
  - sert la page du PC          : http://localhost:8090/        (lien LoRa via la Seeeduino, LiDAR du Pi)
  - sert la page du telephone   : http://<IP du PC>:8090/cp     (Command Post)
  - relaie l'etat du PC vers le telephone, et les ordres du telephone vers le PC (puis LoRa -> Executor)
  - convertit les positions des robots (x avant, y gauche, en cm depuis la porte) en GPS grace a l'ancre

Aucune installation : Python 3 seul (bibliotheque standard).
Reseau local uniquement (hotspot du PC ou box). Ne pas exposer sur Internet.
Les ordres du telephone demandent le code PIN affiche sur la page du PC.
"""
import json
import math
import os
import random
import socket
import threading
import time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs

PORT = 8090
HERE = os.path.dirname(os.path.abspath(__file__))

# Ancre : position GPS de la porte d'entree et direction (cap boussole, en degres) vers laquelle
# les robots regardent au depart. A regler sur le terrain (valeurs du briefing du repo par defaut).
ANCHOR = {"lat0": 36.8065, "lon0": 10.1815, "yaw_deg": 0.0}

PIN = "%04d" % random.randint(0, 9999)
lock = threading.Lock()
state = {"t": 0, "data": None}          # dernier etat pousse par la page du PC
orders = []                             # {id, cmd, label, status, cls, t}
next_order = 1
last_phone = 0.0                        # derniere visite du telephone


def to_gps(x_cm, y_cm):
    x, y = x_cm / 100.0, y_cm / 100.0
    yaw = math.radians(ANCHOR["yaw_deg"])
    north = x * math.cos(yaw) + y * math.sin(yaw)
    east = x * math.sin(yaw) - y * math.cos(yaw)
    lat = ANCHOR["lat0"] + north / 111320.0
    lon = ANCHOR["lon0"] + east / (111320.0 * math.cos(math.radians(ANCHOR["lat0"])))
    return round(lat, 7), round(lon, 7)


def local_ips():
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def is_local(self):
        return self.client_address[0] in ("127.0.0.1", "::1")

    def send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def file(self, name):
        try:
            with open(os.path.join(HERE, name), "rb") as f:
                self.send(200, f.read(), "text/html; charset=utf-8")
        except OSError:
            self.send(404, {"error": "fichier manquant: " + name})

    def body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n > 2_000_000:
            return None
        try:
            return json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return None

    # ---------------- GET ----------------
    def do_GET(self):
        global last_phone
        u = urlparse(self.path)
        p = u.path
        if p == "/":
            # la page du PC (lien LoRa) n'est servie qu'au PC lui-meme
            if not self.is_local():
                self._redirect("/cp")
                return
            return self.file("outside_network.html")
        if p in ("/cp", "/cp/"):
            return self.file("command_post.html")
        if p == "/api/info" and self.is_local():
            with lock:
                age = time.time() - last_phone if last_phone else None
            return self.send(200, {"pin": PIN, "port": PORT, "ips": local_ips(),
                                   "phone_age": age, "anchor": ANCHOR})
        if p == "/api/state":
            with lock:
                if not self.is_local():
                    last_phone = time.time()
                d = state["data"]
                out = {"server_time": time.time(), "pc_age": (time.time() - state["t"]) if state["t"] else None,
                       "anchor": ANCHOR, "orders": orders[-15:], "data": None}
                if d is not None:
                    d = json.loads(json.dumps(d))
                    for e in d.get("events", []):
                        e["lat"], e["lon"] = to_gps(e.get("x", 0), e.get("y", 0))
                    w = d.get("writer")
                    if w:
                        w["lat"], w["lon"] = to_gps(w.get("x", 0), w.get("y", 0))
                    out["data"] = d
            return self.send(200, out)
        if p == "/api/orders" and self.is_local():
            after = int((parse_qs(u.query).get("after") or ["0"])[0])
            with lock:
                return self.send(200, [o for o in orders if o["id"] > after and o["status"] == "new"])
        self.send(404, {"error": "inconnu"})

    def _redirect(self, to):
        self.send_response(302)
        self.send_header("Location", to)
        self.send_header("Content-Length", "0")
        self.end_headers()

    # ---------------- POST ----------------
    def do_POST(self):
        global next_order
        p = urlparse(self.path).path
        b = self.body()
        if b is None:
            return self.send(400, {"error": "json invalide"})
        if p == "/api/state" and self.is_local():
            with lock:
                state["data"] = b
                state["t"] = time.time()
            return self.send(200, {"ok": True})
        if p == "/api/order_status" and self.is_local():
            with lock:
                for o in orders:
                    if o["id"] == b.get("id"):
                        o["status"] = str(b.get("status", ""))[:80]
                        o["cls"] = str(b.get("cls", ""))[:10]
            return self.send(200, {"ok": True})
        if p == "/api/order":
            if not self.is_local() and self.headers.get("X-PIN") != PIN:
                return self.send(403, {"error": "code PIN incorrect"})
            cmd = str(b.get("cmd", ""))
            ok = cmd in ("HOME", "STOP", "FOLLOW") or (
                cmd.startswith("GOTO,") and len(cmd.split(",")) == 3 and
                all(s.lstrip("-").isdigit() and abs(int(s)) < 5000 for s in cmd.split(",")[1:]))
            if not ok:
                return self.send(400, {"error": "ordre refuse"})
            with lock:
                o = {"id": next_order, "cmd": cmd, "label": str(b.get("label", cmd))[:80],
                     "status": "new", "cls": "wait", "t": time.time()}
                next_order += 1
                orders.append(o)
                del orders[:-50]
            return self.send(200, o)
        self.send(404, {"error": "inconnu"})


def main():
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), H)
    print("=" * 60)
    print(" The Living Map - Outside Network Area (PC)")
    print("=" * 60)
    print(" Page du PC        : http://localhost:%d/" % PORT)
    for ip in local_ips():
        print(" Page du telephone : http://%s:%d/cp" % (ip, PORT))
    print(" Code PIN des ordres : %s" % PIN)
    print(" (Ctrl+C pour arreter)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
