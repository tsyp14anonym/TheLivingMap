#!/usr/bin/env python3
"""YDLIDAR TG30 : acquisition + visualisation web, reservee au reseau local.

Parametres (variables d'environnement, lues dans ~/lidar-tg30/config.env
par le service systemd, ou options en ligne de commande) :
  LIDAR_PORT         chemin du port serie (de preference /dev/serial/by-id/...)
  LIDAR_BAUD         512000 pour le TG30
  LIDAR_FREQ         frequence de scan demandee en Hz (TG30 : 3 a 16)
  LIDAR_SAMPLE_RATE  frequence d'echantillonnage en kHz (TG30 : 20, 18 ou 10)
  HTTP_PORT          port de l'affichage web (8080 par defaut)

Liaison robot (Arduino Mega relie au Pi en USB) :
  ROBOT_LINK         1 (defaut) = envoyer les distances a l'Arduino, 0 = desactive
  ARDUINO_PORT       auto (defaut) ou chemin, ex. /dev/serial/by-id/usb-Arduino...
  ARDUINO_BAUD       115200
  LIDAR_FRONT_DEG    angle LiDAR (degres) qui correspond a l'avant du robot (defaut 0)
  LIDAR_LEFT_SIGN    1 si la gauche du robot est a +90 deg dans l'affichage, -1 sinon
  ROBOT_MIN_RANGE    distance min (m) en dessous de laquelle on ignore les points
                     (defaut 0.06 = presque rien ; le TG30 mesure des 0.05 m)
  ROBOT_HALF_WIDTH   demi-largeur du couloir surveille devant le robot (m), defaut 0.13
                     (= demi-largeur du robot + ~3 cm de marge)
Toutes les ~100 ms (a chaque scan) le Pi envoie a l'Arduino une ligne :
  D,<gauche>,<avant_gauche>,<avant>,<droite>,<mur_mm>,<mur_angle>\\n
  (millimetres, 9999 = rien vu ; mur_mm = distance perpendiculaire au mur gauche
   ajuste par une droite, mur_angle en dixiemes de degre, >0 = le mur s'ecarte)
L'Arduino renvoie des lignes d'etat : S,<etat>,<ultrason_cm>,<pwm_g>,<pwm_d>
Detections vision (service vision_service.py) : POST /api/event?type=HUMAN|ANIMAL|FIRE|GAS&conf=87
  -> memorisees (GET /api/events) et envoyees a la Mega : H,<TYPE>,<conf>\n
Commandes web (reseau local) : POST /api/robot?cmd=go | stop | move&l=<pwm>&r=<pwm> | speed&v=<pwm>
                                POST /api/system?cmd=shutdown|reboot&confirm=1
"""
import argparse
import glob
import ipaddress
import json
import math
import os
import select
import signal
import subprocess
import sys
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import ydlidar

HERE = os.path.dirname(os.path.abspath(__file__))


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def read_kb(path, key):
    try:
        with open(path) as f:
            for line in f:
                if line.startswith(key + ":"):
                    return int(line.split()[1])
    except OSError:
        pass
    return None


def cpu_temp():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return round(int(f.read().strip()) / 1000.0, 1)
    except (OSError, ValueError):
        return None


# Secteurs vus par le robot : nom -> (angle central en degres, demi-largeur).
# Angles dans le repere du robot : 0 = avant, +90 = gauche, -90 = droite.
SECTORS = (("left", 90.0, 10.0), ("front_left", 45.0, 8.0),
           ("front", 0.0, 10.0), ("right", -90.0, 10.0))
FAR_MM = 9999


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def sector_distances(points, front_deg=0.0, left_sign=1, min_range=0.06, half_width=0.13,
                     path_start=0.05):
    """points : iterable de (angle_rad, range_m). Renvoie {secteur: mm}.
    Petits objets NON ignores : on prend le 2e point le plus proche du secteur
    (un seul point isole = bruit possible ; 2 points = objet reel, meme fin).
    "front" = plus proche obstacle dans le COULOIR que le robot va traverser
    (largeur 2 x half_width), pas seulement dans le cone de +/-10 degres."""
    buckets = {name: [] for name, _, _ in SECTORS}
    path = []                                   # distances devant, dans la largeur du robot
    for a, r in points:
        if r < min_range:
            continue
        d = wrap180(left_sign * (math.degrees(a) - front_deg))
        for name, c, hw in SECTORS:
            if abs(wrap180(d - c)) <= hw:
                buckets[name].append(r)
        t = math.radians(d)
        x, y = r * math.cos(t), r * math.sin(t)  # x vers l'avant, y vers la gauche
        if x > path_start and abs(y) <= half_width:   # devant, dans la largeur du robot
            path.append(x)
    out = {}
    for name, b in buckets.items():
        if len(b) < 2:
            out[name] = FAR_MM
        else:
            b.sort()
            out[name] = min(FAR_MM, int(b[1] * 1000))
    if len(path) >= 2:
        path.sort()
        out["front"] = min(out["front"], int(path[1] * 1000))
    return out


def fit_line(xy):
    """Moindres carres y = m*x + b. Renvoie (m, b) ou None."""
    n = len(xy)
    if n < 8:
        return None
    sx = sum(p[0] for p in xy); sy = sum(p[1] for p in xy)
    sxx = sum(p[0] * p[0] for p in xy); sxy = sum(p[0] * p[1] for p in xy)
    den = n * sxx - sx * sx
    if abs(den) < 1e-9:
        return None
    m = (n * sxy - sx * sy) / den
    return m, (sy - m * sx) / n


def left_wall(points, front_deg=0.0, left_sign=1, min_range=0.06, max_range=1.5):
    """Mur de gauche : droite ajustee sur les points entre 60 et 120 deg.
    Repere robot : x vers l'avant, y vers la gauche.
    Renvoie (distance_perpendiculaire_mm, angle_dixiemes_de_degre) ;
    angle > 0 = le mur s'ecarte vers la gauche devant (le robot s'en eloigne).
    (9999, 0) si pas de mur exploitable."""
    xy = []
    for a, r in points:
        if r < min_range or r > max_range:
            continue
        d = wrap180(left_sign * (math.degrees(a) - front_deg))
        if 60.0 <= d <= 120.0:
            t = math.radians(d)
            xy.append((r * math.cos(t), r * math.sin(t)))
    f = fit_line(xy)
    if f is None:
        return FAR_MM, 0
    m, b = f
    k = math.sqrt(1 + m * m)
    inl = [p for p in xy if abs(p[1] - (m * p[0] + b)) / k < 0.05]  # 2e passe sans les points parasites
    if len(inl) >= 8:
        f = fit_line(inl) or f
        m, b = f
        k = math.sqrt(1 + m * m)
    if b <= 0:
        return FAR_MM, 0
    return min(FAR_MM, int(b / k * 1000)), int(round(math.degrees(math.atan(m)) * 10))


class RobotLink(threading.Thread):
    """Liaison serie avec l'Arduino Mega (stdlib uniquement : termios)."""

    def __init__(self, port, baud, lidar_port):
        super().__init__(daemon=True, name="robot")
        self.want_port = port
        self.baud = baud
        self.lidar_real = os.path.realpath(lidar_port)
        self.fd = None
        self.port = None
        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.sent = 0
        self.last_status = None   # dernier "S,..." recu
        self.last_status_t = None
        self._warned = False
        # La Mega redemarre a l'ouverture du port (DTR) ; son bootloader peut rester
        # bloque si on lui envoie des donnees pendant ce temps : on attend avant d'ecrire.
        self.boot_delay = 2.5
        self.ready_at = 0.0
        # Vitesse du suivi de mur choisie dans la page : gardee dans un fichier
        # et renvoyee a la Mega a chaque (re)connexion.
        self.settings_path = os.path.join(HERE, "robot_settings.json")
        self.speed = None
        self.speed_sent = False
        try:
            with open(self.settings_path) as f:
                self.speed = int(json.load(f).get("speed"))
        except (OSError, ValueError, TypeError):
            pass

    def _candidates(self):
        if self.want_port and self.want_port != "auto":
            return [self.want_port]
        c = []
        for p in sorted(glob.glob("/dev/serial/by-id/*")):
            if os.path.realpath(p) != self.lidar_real:
                c.append(p)
        for p in sorted(glob.glob("/dev/ttyACM*")):
            if not any(os.path.realpath(x) == p for x in c):
                c.append(p)
        # les cartes Arduino d'abord
        c.sort(key=lambda p: (0 if ("arduino" in p.lower() or "ACM" in p) else 1))
        return c

    def _open(self, path):
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            at = termios.tcgetattr(fd)
            speed = getattr(termios, "B%d" % self.baud)
            at[0] = 0                                             # iflag
            at[1] = 0                                             # oflag
            at[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag
            at[3] = 0                                             # lflag
            at[4] = at[5] = speed
            at[6][termios.VMIN] = 0
            at[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, at)
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise
        return fd

    def _close(self):
        with self.lock:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                except OSError:
                    pass
            self.fd = None
            self.port = None

    def send(self, line):
        with self.lock:
            fd = self.fd
            if fd is None or time.time() < self.ready_at:
                return False
            try:
                os.write(fd, line.encode())
                self.sent += 1
                return True
            except BlockingIOError:
                return False          # tampon plein : on saute cette trame
            except OSError:
                pass
        log("Arduino deconnecte (%s)" % self.port)
        self._close()
        return False

    def run(self):
        buf = b""
        while not self.stop_evt.is_set():
            if self.fd is None:
                for path in self._candidates():
                    try:
                        fd = self._open(path)
                    except OSError:
                        continue
                    with self.lock:
                        self.fd, self.port = fd, path
                        self.ready_at = time.time() + self.boot_delay
                        self.speed_sent = False
                    log("Arduino connecte sur %s (%d bauds), demarrage de la carte..." % (path, self.baud))
                    self._warned = False
                    buf = b""
                    break
                if self.fd is None:
                    if not self._warned:
                        log("Arduino introuvable (branchez la Mega en USB sur le Pi) ; nouvel essai toutes les 3 s")
                        self._warned = True
                    self.stop_evt.wait(3)
                    continue
            if self.speed is not None and not self.speed_sent and time.time() >= self.ready_at:
                self.speed_sent = self.send("V,%d\n" % self.speed)
            fd = self.fd
            try:
                r, _, _ = select.select([fd], [], [], 0.2)
                if not r:
                    continue
                data = os.read(fd, 512)
                if not data:
                    raise OSError("fin de flux")
            except (OSError, ValueError):
                log("Arduino deconnecte (%s)" % self.port)
                self._close()
                continue
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.strip().decode("ascii", "replace")
                if line.startswith("S,"):
                    with self.lock:
                        self.last_status, self.last_status_t = line, time.time()
                elif line:
                    log("Arduino: " + line[:120])
            if len(buf) > 4096:
                buf = b""
        self._close()

    def set_speed(self, v):
        self.speed = v
        try:
            with open(self.settings_path, "w") as f:
                json.dump({"speed": v}, f)
        except OSError as e:
            log("Vitesse non sauvegardee : %s" % e)
        self.speed_sent = self.send("V,%d\n" % v)
        return self.speed_sent

    def snapshot(self):
        with self.lock:
            st, t = self.last_status, self.last_status_t
            s = {"arduino_port": self.port,
                 "arduino_connected": self.fd is not None and time.time() >= self.ready_at,
                 "frames_sent": self.sent, "speed_wanted": self.speed}
        if st and t and time.time() - t < 2:
            f = st.split(",")
            if len(f) >= 5:
                s.update({"robot_state": f[1], "ultrasonic_cm": f[2],
                          "pwm_left": f[3], "pwm_right": f[4]})
                if len(f) >= 6:
                    s["robot_speed"] = f[5]
        return s


class Lidar(threading.Thread):
    MAX_CONSECUTIVE_FAILURES = 20  # puis reconnexion complete

    def __init__(self, args):
        super().__init__(daemon=True, name="lidar")
        self.a = args
        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.want_points_until = 0.0  # on ne convertit les points que si quelqu'un regarde
        self.frame = b'{"seq":0,"pts":[]}'
        self.seq = 0
        self.stats = {
            "connected": False,
            "scans": 0,
            "failures": 0,
            "reconnects": 0,
            "init_failures": 0,
            "last_points": 0,
            "sdk_hz": 0.0,
            "measured_hz": 0.0,
            "last_scan_time": None,
        }
        self._win_t0 = time.time()
        self._win_n = 0
        self.robot = None        # RobotLink, branche par main()
        self.sectors = None

    def _make(self):
        a = self.a
        lid = ydlidar.CYdLidar()
        lid.setlidaropt(ydlidar.LidarPropSerialPort, a.port)
        lid.setlidaropt(ydlidar.LidarPropSerialBaudrate, int(a.baud))
        lid.setlidaropt(ydlidar.LidarPropLidarType, ydlidar.TYPE_TOF)
        lid.setlidaropt(ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL)
        lid.setlidaropt(ydlidar.LidarPropScanFrequency, float(a.freq))
        lid.setlidaropt(ydlidar.LidarPropSampleRate, int(a.sample_rate))
        lid.setlidaropt(ydlidar.LidarPropSingleChannel, False)
        intensity = getattr(ydlidar, "LidarPropIntenstiy", None)  # orthographe du SDK
        if intensity is None:
            intensity = getattr(ydlidar, "LidarPropIntensity", None)
        if intensity is not None:
            lid.setlidaropt(intensity, False)
        lid.setlidaropt(ydlidar.LidarPropMaxAngle, 180.0)
        lid.setlidaropt(ydlidar.LidarPropMinAngle, -180.0)
        lid.setlidaropt(ydlidar.LidarPropMaxRange, 30.0)
        lid.setlidaropt(ydlidar.LidarPropMinRange, 0.05)
        return lid

    def run(self):
        while not self.stop_evt.is_set():
            log("Connexion au LiDAR sur %s a %s bauds (freq %s Hz, echantillonnage %s k)"
                % (self.a.port, self.a.baud, self.a.freq, self.a.sample_rate))
            laser = self._make()
            ok = laser.initialize()
            if ok:
                ok = laser.turnOn()
            if not ok:
                with self.lock:
                    self.stats["init_failures"] += 1
                log("ERREUR : initialisation ou demarrage du LiDAR impossible : %s"
                    % (laser.DescribeError() if hasattr(laser, "DescribeError") else "?"))
                try:
                    laser.turnOff()
                except Exception:
                    pass
                laser.disconnecting()
                self.stop_evt.wait(3)
                continue

            log("LiDAR demarre.")
            with self.lock:
                self.stats["connected"] = True
            scan = ydlidar.LaserScan()
            consecutive = 0
            while not self.stop_evt.is_set():
                if laser.doProcessSimple(scan):
                    consecutive = 0
                    self._on_scan(scan)
                else:
                    consecutive += 1
                    with self.lock:
                        self.stats["failures"] += 1
                    if consecutive >= self.MAX_CONSECUTIVE_FAILURES:
                        log("ERREUR : %d echecs consecutifs, reconnexion." % consecutive)
                        break
            with self.lock:
                self.stats["connected"] = False
            try:
                laser.turnOff()
            finally:
                laser.disconnecting()
            if not self.stop_evt.is_set():
                with self.lock:
                    self.stats["reconnects"] += 1
                self.stop_evt.wait(2)
        log("LiDAR arrete.")

    def _on_scan(self, scan):
        now = time.time()
        n = scan.points.size()
        st = scan.config.scan_time
        sdk_hz = (1.0 / st) if st > 0 else 0.0
        self._win_n += 1
        with self.lock:
            s = self.stats
            s["scans"] += 1
            s["last_points"] = n
            s["sdk_hz"] = round(sdk_hz, 2)
            s["last_scan_time"] = now
            if now - self._win_t0 >= 5.0:
                s["measured_hz"] = round(self._win_n / (now - self._win_t0), 2)
                self._win_t0, self._win_n = now, 0
        if self.robot is not None:
            raw = [(p.angle, p.range) for p in scan.points]
            sec = sector_distances(raw, self.a.front_deg, self.a.left_sign, self.a.min_range,
                                   self.a.half_width)
            sec["wall_mm"], sec["wall_ddeg"] = left_wall(raw, self.a.front_deg, self.a.left_sign,
                                                         self.a.min_range)
            self.robot.send("D,%d,%d,%d,%d,%d,%d\n" % (
                sec["left"], sec["front_left"], sec["front"], sec["right"],
                sec["wall_mm"], sec["wall_ddeg"]))
            with self.lock:
                self.sectors = sec
        if now < self.want_points_until:
            pts = []
            for p in scan.points:
                r = p.range
                if r > 0:
                    pts.append(int(p.angle * 1000))  # milliradians
                    pts.append(int(r * 1000))        # millimetres
            self.seq += 1
            frame = json.dumps({"seq": self.seq, "t": round(now, 3), "hz": round(sdk_hz, 2),
                                "n": n, "pts": pts}, separators=(",", ":")).encode()
            with self.lock:
                self.frame = frame

    def snapshot(self):
        with self.lock:
            s = dict(self.stats)
        now = time.time()
        s["last_scan_age_s"] = round(now - s["last_scan_time"], 2) if s["last_scan_time"] else None
        s["uptime_s"] = round(now - STARTED, 1)
        s["rss_mb"] = round((read_kb("/proc/self/status", "VmRSS") or 0) / 1024.0, 1)
        avail = read_kb("/proc/meminfo", "MemAvailable")
        s["mem_available_mb"] = round(avail / 1024.0) if avail else None
        s["cpu_temp_c"] = cpu_temp()
        s["load1"] = round(os.getloadavg()[0], 2)
        s["port"] = self.a.port
        s["baud"] = int(self.a.baud)
        s["requested_hz"] = float(self.a.freq)
        s["sample_rate_k"] = int(self.a.sample_rate)
        with self.lock:
            s["sectors_mm"] = dict(self.sectors) if self.sectors else None
        if self.robot is not None:
            s.update(self.robot.snapshot())
        s["robot_link"] = self.robot is not None
        s["front_deg"] = float(self.a.front_deg)
        s["left_sign"] = int(self.a.left_sign)
        return s


EVENTS = []                       # detections recentes (vision) : {t, type, conf, src, sent}
EVENTS_LOCK = threading.Lock()
EVENT_TYPES = ("HUMAN", "ANIMAL", "FIRE", "GAS")


def add_event(etype, conf, src):
    sent = LIDAR.robot.send("H,%s,%d\n" % (etype, conf)) if LIDAR.robot is not None else False
    ev = {"t": round(time.time(), 1), "type": etype, "conf": conf, "src": src, "sent": sent}
    with EVENTS_LOCK:
        EVENTS.append(ev)
        del EVENTS[:-30]
    log("VISION %s %d%% (%s) -> Mega : %s" % (etype, conf, src, "envoye" if sent else "Mega non connectee"))
    return ev


def is_local(addr):
    try:
        ip = ipaddress.ip_address(addr)
    except ValueError:
        return False
    return ip.is_private or ip.is_loopback or ip.is_link_local


class Handler(BaseHTTPRequestHandler):
    server_version = "lidar-tg30"

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if not is_local(self.client_address[0]):
            return self._send(403, b"Acces reserve au reseau local\n", "text/plain; charset=utf-8")
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            with open(os.path.join(HERE, "viewer.html"), "rb") as f:
                return self._send(200, f.read(), "text/html; charset=utf-8")
        if path == "/api/scan":
            LIDAR.want_points_until = time.time() + 3.0
            with LIDAR.lock:
                body = LIDAR.frame
            return self._send(200, body, "application/json")
        if path == "/api/stats":
            return self._send(200, json.dumps(LIDAR.snapshot()).encode(), "application/json")
        if path == "/api/events":
            with EVENTS_LOCK:
                body = json.dumps(EVENTS[-15:][::-1]).encode()
            return self._send(200, body, "application/json")
        return self._send(404, b"introuvable\n", "text/plain; charset=utf-8")

    def _system(self, query):
        params = dict(kv.partition("=")[::2] for kv in query.split("&") if kv)
        action = {"shutdown": "poweroff", "reboot": "reboot"}.get(params.get("cmd"))
        if action is None or params.get("confirm") != "1":
            return self._send(400, b'{"ok":false,"err":"cmd=shutdown|reboot&confirm=1"}', "application/json")
        log("Demande depuis la page web : %s du Raspberry Pi (client %s)" % (action, self.client_address[0]))
        if LIDAR.robot is not None:
            LIDAR.robot.send("X\n")            # arret du robot d'abord
        threading.Thread(target=power_action, args=(action,), daemon=True).start()
        return self._send(200, b'{"ok":true}', "application/json")

    def do_POST(self):
        if not is_local(self.client_address[0]):
            return self._send(403, b"Acces reserve au reseau local\n", "text/plain; charset=utf-8")
        path, _, query = self.path.partition("?")
        if path == "/api/system":
            return self._system(query)
        if path == "/api/event":
            q = dict(kv.partition("=")[::2] for kv in query.split("&") if kv)
            etype = q.get("type", "").upper()
            try:
                conf = max(0, min(100, int(q.get("conf", "0"))))
            except ValueError:
                conf = 0
            if etype not in EVENT_TYPES:
                return self._send(400, b'{"ok":false,"err":"type=HUMAN|ANIMAL|FIRE|GAS"}', "application/json")
            ev = add_event(etype, conf, q.get("src", "web")[:12])
            return self._send(200, json.dumps({"ok": True, "sent": ev["sent"]}).encode(), "application/json")
        if path != "/api/robot":
            return self._send(404, b"introuvable\n", "text/plain; charset=utf-8")
        cmd = dict(kv.partition("=")[::2] for kv in query.split("&") if kv).get("cmd")
        if LIDAR.robot is None:
            return self._send(409, b'{"ok":false,"err":"liaison robot desactivee"}', "application/json")
        params = dict(kv.partition("=")[::2] for kv in query.split("&") if kv)
        if cmd == "move":            # conduite manuelle, repetee toutes les ~150 ms par la page
            try:
                l = max(-255, min(255, int(params.get("l", "0"))))
                r = max(-255, min(255, int(params.get("r", "0"))))
            except ValueError:
                return self._send(400, b'{"ok":false,"err":"l et r entiers"}', "application/json")
            ok = LIDAR.robot.send("M,%d,%d\n" % (l, r))
            return self._send(200 if ok else 503, json.dumps({"ok": ok}).encode(), "application/json")
        if cmd == "speed":           # vitesse du suivi de mur
            try:
                v = max(0, min(255, int(params.get("v", ""))))
            except ValueError:
                return self._send(400, b'{"ok":false,"err":"v entier"}', "application/json")
            ok = LIDAR.robot.set_speed(v)
            log("Vitesse du suivi de mur : %d (%s)" % (v, "envoyee" if ok else "sera envoyee a la connexion"))
            return self._send(200, json.dumps({"ok": ok, "saved": True}).encode(), "application/json")
        line = {"go": "G\n", "stop": "X\n"}.get(cmd)
        if line is None:
            return self._send(400, b'{"ok":false,"err":"cmd=go, stop ou move"}', "application/json")
        ok = LIDAR.robot.send(line)
        log("Commande robot %s : %s" % (cmd, "envoyee" if ok else "Arduino non connecte"))
        return self._send(200 if ok else 503, json.dumps({"ok": ok}).encode(), "application/json")


def power_action(action):
    """Arret / redemarrage du Pi (autorise sans mot de passe par /etc/sudoers.d/lidar-tg30-power)."""
    time.sleep(1.5)                      # laisse partir la reponse HTTP
    try:
        r = subprocess.run(["sudo", "-n", "/usr/bin/systemctl", action],
                           capture_output=True, text=True, timeout=20)
        if r.returncode != 0:
            log("Echec %s : %s" % (action, (r.stderr or r.stdout).strip()[:200]))
    except Exception as e:
        log("Echec %s : %s" % (action, e))


def stats_logger(stop_evt):
    while not stop_evt.wait(10):
        s = LIDAR.snapshot()
        log("STATS scans=%(scans)d echecs=%(failures)d reconnexions=%(reconnects)d "
            "points=%(last_points)d freq_sdk=%(sdk_hz)sHz freq_mesuree=%(measured_hz)sHz "
            "rss=%(rss_mb)sMo mem_dispo=%(mem_available_mb)sMo temp=%(cpu_temp_c)sC" % s)
        if s.get("robot_link"):
            sec = s.get("sectors_mm") or {}
            log("ROBOT arduino=%s trames=%s gauche=%s avant_g=%s avant=%s droite=%s etat=%s us=%s"
                % (s.get("arduino_port") or "absent", s.get("frames_sent"), sec.get("left"),
                   sec.get("front_left"), sec.get("front"), sec.get("right"),
                   s.get("robot_state", "-"), s.get("ultrasonic_cm", "-")))


def main():
    env = os.environ.get
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default=env("LIDAR_PORT", "/dev/ydlidar"))
    p.add_argument("--baud", type=int, default=int(env("LIDAR_BAUD", "512000")))
    p.add_argument("--freq", type=float, default=float(env("LIDAR_FREQ", "10")))
    p.add_argument("--sample-rate", type=int, default=int(env("LIDAR_SAMPLE_RATE", "20")))
    p.add_argument("--http-port", type=int, default=int(env("HTTP_PORT", "8080")))
    p.add_argument("--bind", default=env("HTTP_BIND", "0.0.0.0"))
    p.add_argument("--robot-link", type=int, default=int(env("ROBOT_LINK", "1")))
    p.add_argument("--arduino-port", default=env("ARDUINO_PORT", "auto"))
    p.add_argument("--arduino-baud", type=int, default=int(env("ARDUINO_BAUD", "115200")))
    p.add_argument("--front-deg", type=float, default=float(env("LIDAR_FRONT_DEG", "0")))
    p.add_argument("--left-sign", type=int, default=int(env("LIDAR_LEFT_SIGN", "1")))
    p.add_argument("--min-range", type=float, default=float(env("ROBOT_MIN_RANGE", "0.06")))
    p.add_argument("--half-width", type=float, default=float(env("ROBOT_HALF_WIDTH", "0.13")))
    args = p.parse_args()

    global LIDAR, STARTED
    STARTED = time.time()
    if hasattr(ydlidar, "os_init"):
        ydlidar.os_init()
    LIDAR = Lidar(args)
    if args.robot_link:
        LIDAR.robot = RobotLink(args.arduino_port, args.arduino_baud, args.port)
        LIDAR.robot.start()

    httpd = ThreadingHTTPServer((args.bind, args.http_port), Handler)
    httpd.daemon_threads = True
    stop_evt = threading.Event()

    def on_signal(signum, frame):
        log("Signal %d recu, arret..." % signum)
        stop_evt.set()
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)

    LIDAR.start()
    threading.Thread(target=stats_logger, args=(stop_evt,), daemon=True).start()
    log("Affichage web sur le port %d (reseau local uniquement)" % args.http_port)
    try:
        httpd.serve_forever(poll_interval=0.5)
    finally:
        if LIDAR.robot is not None:
            LIDAR.robot.send("X\n")       # arret du robot avant de couper
        LIDAR.stop_evt.set()
        LIDAR.join(timeout=8)
        if LIDAR.robot is not None:
            LIDAR.robot.stop_evt.set()
            LIDAR.robot.join(timeout=2)
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
