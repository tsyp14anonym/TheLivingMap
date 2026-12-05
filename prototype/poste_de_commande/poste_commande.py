#!python
# =====================================================================
#  THE LIVING MAP - POSTE DE COMMANDEMENT (serveur du PC = la camionnette)
#
#  Le PC (Outside Network Area) est branche a la Seeeduino "PC" en USB.
#  Ce programme :
#    - lit la radio : Writer ($T position, $B balises, $E evenements)
#                     Executor (#S statut, #A accuses de reception)
#    - sert la page du poste de commandement (telephone) sur le Wi-Fi local
#    - envoie les ordres du telephone a l'Executor : #C,id,GOTO,x,y ... (repetes jusqu'a l'accuse #A)
#
#  Lancer :   python poste_commande.py --port COM5          (vrai materiel)
#             python poste_commande.py --demo               (robots simules, sans materiel)
#  Puis sur le telephone (meme Wi-Fi que le PC) : ouvrir l'adresse affichee, ex. http://192.168.137.1:8090
#
#  Necessite : Python 3.8+ et  pip install pyserial   (pas besoin de pyserial en --demo)
# =====================================================================
import argparse, json, math, os, re, socket, sys, threading, time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

HERE = os.path.dirname(os.path.abspath(__file__))
LOCK = threading.RLock()

# ------------------------------------------------------------------ etat
PRIO = {"HUMAN": 0, "FIRE": 1, "GAS": 1, "ANIMAL": 2}          # 0 = le plus urgent
S = {
    "writer":   {"t": 0, "etat": "", "x": 0, "y": 0, "cap": 0, "trail": []},
    "executor": {"t": 0, "etat": "", "x": 0, "y": 0, "cap": 0, "n": 0, "tx": 0, "ty": 0, "rssi": None, "trail": []},
    "radio":    {"hb": 0, "tx": 0, "fail": 0, "rx": 0, "port": "", "connected": False},
    "beacons":  [],            # {id,type,prio,x,y,conf,n,t,status}
    "log":      [],
    "auto":     False,
    "assign":   None,
    "frame":    {"lat": None, "lon": None, "heading": 0.0},   # repere GPS : la porte (0,0) + cap de l'axe x
    "t0":       0,          # heure PC du depart du Writer (pour dater les balises)
    "ttl":      {"aging": 120, "stale": 600},   # secondes : balise vieillissante / perimee          # id de la balise en cours de traitement par l'Executor
}
_next_bid = 1
_cmd_id = int.from_bytes(os.urandom(2), "big") % 9000 + 100
_pending = {}                  # id -> {"line","n","t","event"}
_cmd_q = []                    # file d'ordres en attente : (commande, essais, groupe)
_grp_seq = 0
_pend_paths = []               # trajectoires completes arrivees avant leur balise : (t, points)
_path_parts = {}               # reassemblage des paquets $P : id -> {n, c:{seq:[pts]}, t}
_cmd_busy = False
SER = None
SER_LOCK = threading.Lock()
DEMO = None


def to_gps(x_cm, y_cm):
    """Repere prive du robot -> GPS. Origine = la porte ; x = avant, y = gauche ;
    heading = cap compas (degres, depuis le nord, sens horaire) de l'axe x au depart."""
    f = S["frame"]
    if f["lat"] is None or f["lon"] is None:
        return None
    h = math.radians(f["heading"])
    x, y = x_cm / 100.0, y_cm / 100.0                         # metres
    north = x * math.cos(h) + y * math.sin(h)
    east = x * math.sin(h) - y * math.cos(h)
    lat = f["lat"] + north / 111320.0
    lon = f["lon"] + east / (111320.0 * math.cos(math.radians(f["lat"])))
    return [round(lat, 7), round(lon, 7)]


def log(msg, kind="info"):
    with LOCK:
        S["log"].append({"t": time.time(), "k": kind, "m": msg})
        del S["log"][:-80]
    print(time.strftime("%H:%M:%S"), msg, flush=True)


# ------------------------------------------------------------------ lecture radio
RSSI_RE = re.compile(r",R(-?\d+)$")


def to_int(v, d=0):
    try:
        return int(float(v))
    except (ValueError, TypeError):
        return d


def push_trail(rob, x, y):
    tr = rob["trail"]
    if not tr or abs(tr[-1][0] - x) + abs(tr[-1][1] - y) >= 4:
        tr.append([x, y])
        del tr[:-600]


def on_line(raw):
    l = raw.strip()
    if not l:
        return
    rssi = None
    m = RSSI_RE.search(l)
    if m:
        rssi = int(m.group(1))
        l = l[:m.start()]
    p = l.split(",")
    now = time.time()
    with LOCK:
        if l.startswith("#S,") and len(p) >= 8:                       # statut de l'Executor
            e = S["executor"]
            e.update(t=now, etat=p[1], x=to_int(p[2]), y=to_int(p[3]), cap=to_int(p[4]),
                     n=to_int(p[5]), tx=to_int(p[6]), ty=to_int(p[7]))
            if rssi is not None:
                e["rssi"] = rssi
            push_trail(e, e["x"], e["y"])
            update_assignment()
        elif l.startswith("#A,") and len(p) >= 2:                     # accuse de reception
            cid = to_int(p[1], -1)
            pend = _pending.get(cid)
            if pend:
                pend["ok"] = True
                pend["event"].set()
            if rssi is not None:
                S["executor"]["rssi"] = rssi
                S["executor"]["t"] = now
        elif l.startswith("$T,") and len(p) >= 9:                     # telemetrie du Writer
            w = S["writer"]
            w.update(t=now, etat=p[1], x=to_int(p[6]), y=to_int(p[7]), cap=to_int(p[8]))
            push_trail(w, w["x"], w["y"])
        elif l.startswith("$B,"):                                      # balise : $B,id,TYPE,x,y,conf NN%
            q = l.split(",")           # $B,id,TYPE,x,y,conf,t_s
            if len(q) >= 5:
                conf = to_int(re.sub(r"[^0-9]", "", q[5]) if len(q) > 5 else 0)
                t_s = to_int(q[6], -1) if len(q) > 6 else -1
                add_beacon(q[2].strip().upper(), to_int(q[3]), to_int(q[4]), conf, t_s)
        elif l.startswith("$P,") and len(p) >= 4:                     # trajectoire : $P,id,seq,nseq,x,y,x,y,...
            pid, seq, nseq = to_int(p[1]), to_int(p[2]), to_int(p[3])
            pts = [[to_int(p[i]), to_int(p[i + 1])] for i in range(4, len(p) - 1, 2)]
            pp = _path_parts.setdefault(pid, {"n": nseq, "c": {}, "t": now})
            if pp["n"] != nseq:
                pp.update(n=nseq, c={}, t=now)
            pp["c"][seq] = pts
            for k in [k for k, v in _path_parts.items() if now - v["t"] > 180]:
                del _path_parts[k]
            if len(pp["c"]) == pp["n"] and all(i in pp["c"] for i in range(1, pp["n"] + 1)):
                full = [pt for i in range(1, pp["n"] + 1) for pt in pp["c"][i]]
                del _path_parts[pid]
                if len(full) >= 2:
                    attach_path(full)
        elif l.startswith("$E,"):
            if l.startswith("$E,DEPART"):
                S["t0"] = now
            log("Writer : " + l[3:], "writer")
        elif l.startswith("// HB "):
            m2 = re.search(r"tx=(\d+) fail=(\d+) rx=(\d+)", l)
            r = S["radio"]
            r["hb"] = now
            if m2:
                r["tx"], r["fail"], r["rx"] = int(m2.group(1)), int(m2.group(2)), int(m2.group(3))
        elif l.startswith("// no TX DONE"):
            S["radio"]["fail"] += 1


def add_beacon(typ, x, y, conf, t_s=-1):
    global _next_bid
    for b in S["beacons"]:                         # meme type, meme endroit : on met a jour (pas de doublon)
        if b["type"] == typ and b["status"] not in ("DONE", "IGNORED") and math.hypot(b["x"] - x, b["y"] - y) < 60:
            b["n"] += 1
            b["conf"] = max(b["conf"], conf)
            b["t_last"] = time.time()
            return
    # QUAND la balise a ete ecrite : heure du depart + t_s ; sinon heure de reception
    written = S["t0"] + t_s if (t_s >= 0 and S["t0"]) else time.time()
    b = dict(id=_next_bid, type=typ, prio=PRIO.get(typ, 3), x=x, y=y, conf=conf, n=1,
             t=written, t_last=time.time(), status="NEW", path=None, route=None)
    for tp, pts in list(_pend_paths):                          # trajectoire arrivee avant la balise
        if time.time() - tp < 90 and math.hypot(pts[-1][0] - x, pts[-1][1] - y) < 80:
            b["path"] = pts
            _pend_paths.remove((tp, pts))
    _next_bid += 1
    S["beacons"].append(b)
    log("Balise %s #%d en (%d, %d) cm - %d%%" % (typ, b["id"], x, y, conf), "beacon")


def beacon_by_id(bid):
    for b in S["beacons"]:
        if b["id"] == bid:
            return b
    return None


def update_assignment():
    """Suit la mission en cours : arrive / bloque / disponible."""
    a = S["assign"]
    e = S["executor"]
    if a is not None:
        b = beacon_by_id(a)
        if b is None:
            S["assign"] = None
        elif e["etat"] == "ARRIVE" and math.hypot(e["x"] - b["x"], e["y"] - b["y"]) < 40:
            b["status"] = "ARRIVED"
            log("Executor arrive sur la balise #%d (%s)" % (b["id"], b["type"]), "ok")
            S["assign"] = None
        elif e["etat"] == "BLOQUE":
            b["status"] = "BLOCKED"
            log("Executor bloque en route vers la balise #%d" % b["id"], "err")
            S["assign"] = None
    if S["auto"] and S["assign"] is None and time.time() - e["t"] < 6 and e["etat"] in ("ARRET", "ARRIVE"):
        todo = sorted([b for b in S["beacons"] if b["status"] == "NEW" and freshness(b) != "STALE"],
                      key=lambda b: (b["prio"], b["t"]))
        if todo:
            dispatch(todo[0]["id"], auto=True)


def freshness(b, now=None):
    """Vieillissement : FRESH -> AGING -> STALE selon l'age depuis l'ecriture de la balise."""
    age = (now or time.time()) - b["t"]
    return "STALE" if age > S["ttl"]["stale"] else "AGING" if age > S["ttl"]["aging"] else "FRESH"


def simplify(pts, tol):
    """Douglas-Peucker."""
    if len(pts) < 3:
        return pts[:]
    (ax, ay), (bx, by) = pts[0], pts[-1]
    vx, vy = bx - ax, by - ay
    ln = math.hypot(vx, vy)
    dmax, im = 0.0, -1
    for i in range(1, len(pts) - 1):
        px, py = pts[i]
        d = math.hypot(px - ax, py - ay) if ln < 1 else abs(vx * (ay - py) - (ax - px) * vy) / ln
        if d > dmax:
            dmax, im = d, i
    if dmax > tol:
        return simplify(pts[:im + 1], tol)[:-1] + simplify(pts[im:], tol)
    return [pts[0], pts[-1]]


def clean_route(path, end, max_pts=24):
    """Trajectoire brute des encodeurs -> route propre pour l'Executor :
    supprime les points doubles et les boucles (le Writer qui revient sur ses pas), simplifie, finit sur la balise."""
    pts = [list(p) for p in path]
    if not pts or math.hypot(pts[0][0], pts[0][1]) > 8:
        pts.insert(0, [0, 0])
    out, i = [], 0
    while i < len(pts):                                     # boucles : si on repasse a moins de 25 cm d'un point deja vu, on coupe
        out.append(pts[i])
        j = max((k for k in range(i + 3, len(pts)) if math.hypot(pts[k][0] - pts[i][0], pts[k][1] - pts[i][1]) < 25), default=None)
        i = j if j is not None else i + 1
    ded = [out[0]]
    for p in out[1:]:
        if math.hypot(p[0] - ded[-1][0], p[1] - ded[-1][1]) >= 5:
            ded.append(p)
    if math.hypot(ded[-1][0] - end[0], ded[-1][1] - end[1]) > 10:
        ded.append(list(end))
    tol = 10.0
    r = simplify(ded, tol)
    while len(r) > max_pts:
        tol *= 1.5
        r = simplify(ded, tol)
    while len(r) > 1 and math.hypot(r[0][0], r[0][1]) < 8:  # l'Executor est deja a la porte
        r = r[1:]
    return [[int(round(x)), int(round(y))] for x, y in r]


def route_from_trail(b):
    tr = S["writer"]["trail"]
    if len(tr) < 2:
        return None
    k = min(range(len(tr)), key=lambda i: math.hypot(tr[i][0] - b["x"], tr[i][1] - b["y"]))
    if math.hypot(tr[k][0] - b["x"], tr[k][1] - b["y"]) > 80:
        return None
    return tr[:k + 1]


def attach_path(pts):
    """Une trajectoire complete vient d'etre recomposee : on la rattache a la balise ou elle se termine."""
    end = pts[-1]
    with LOCK:
        cands = [b for b in S["beacons"] if b["status"] not in ("IGNORED", "DONE")]
        b = min(cands, key=lambda c: math.hypot(c["x"] - end[0], c["y"] - end[1]), default=None)
        if b is not None and math.hypot(b["x"] - end[0], b["y"] - end[1]) < 80:
            if b.get("path") != pts:
                b["path"] = pts
                log("Trajectoire recue pour la balise #%d : %d points (encodeurs du Writer)" % (b["id"], len(pts)), "beacon")
        else:
            _pend_paths.append((time.time(), pts))
            del _pend_paths[:-6]


def dispatch(bid, auto=False):
    b = beacon_by_id(bid)
    if b is None:
        return False
    global _grp_seq
    _grp_seq += 1
    grp = _grp_seq
    b["status"] = "ASSIGNED"
    b["grp"] = grp
    S["assign"] = bid
    end = [b["x"], b["y"]]
    if b.get("path"):
        route, src = clean_route(b["path"], end), "encodeurs du Writer"
    else:
        tr = route_from_trail(b)
        route, src = (clean_route(tr, end), "trace $T du Writer") if tr else ([end], "ligne droite")
    b["route"], b["route_src"] = route, src
    length = sum(math.hypot(route[i][0] - route[i - 1][0], route[i][1] - route[i - 1][1]) for i in range(1, len(route)))
    log(("[AUTO] " if auto else "") + "Briefing Executor -> balise #%d (%s) : %d points, ~%.1f m, route = %s" %
        (bid, b["type"], len(route), length / 100.0, src), "order")
    if len(route) == 1:
        send_batch(["GOTO,%d,%d" % tuple(route[0])], grp)
    else:
        # l'Executor ne connait ni CLEAR ni GO : GOTO efface l'ancienne mission et part vers le 1er point,
        # puis WP ajoute la suite (s'il est deja arrive au 1er point, il repart tout seul)
        cmds = ["GOTO,%d,%d" % tuple(route[0])]
        for i in range(1, len(route), 8):
            cmds.append("WP," + ",".join("%d,%d" % tuple(p) for p in route[i:i + 8]))
        send_batch(cmds, grp)
    return True


# ------------------------------------------------------------------ envoi des ordres (un par un, repetes jusqu'a l'accuse)
def serial_write(line):
    if DEMO:
        DEMO.on_command(line)
        return True
    with SER_LOCK:
        if SER is None:
            return False
        try:
            SER.write((line + "\n").encode())
            return True
        except Exception as ex:                                   # noqa: BLE001
            log("Ecriture serie : %s" % ex, "err")
            return False


def _transmit(cmd, tries):
    global _cmd_id
    _cmd_id += 1
    cid = _cmd_id
    line = "#C,%d,%s" % (cid, cmd)
    ev = threading.Event()
    pend = {"ev": ev, "event": ev, "ok": False}
    _pending[cid] = pend
    ok = False
    for n in range(1, tries + 1):
        serial_write(line)
        log(("-> " if n == 1 else "~> (essai %d) " % n) + line, "tx")
        if ev.wait(0.9):
            ok = True
            break
    _pending.pop(cid, None)
    if ok:
        log("Accuse recu : %s" % cmd, "ok")
    else:
        log("PAS d'accuse pour %s" % cmd, "err")
    return ok


def send_cmd(cmd, tries=8):
    """STOP part tout de suite ; les autres ordres sont mis en file."""
    if cmd == "STOP":
        with LOCK:
            _cmd_q.clear()
        threading.Thread(target=_transmit, args=(cmd, 12), daemon=True).start()
        return
    _enqueue([(cmd, tries, None)])


def send_batch(cmds, grp):
    """Briefing : plusieurs ordres a la suite, tout ou rien (si un ordre n'est pas acquitte, on annule la suite)."""
    _enqueue([(c, 8, grp) for c in cmds])


def _enqueue(items):
    global _cmd_busy
    with LOCK:
        _cmd_q.extend(items)
        if _cmd_busy:
            return
        _cmd_busy = True
    threading.Thread(target=_pump, daemon=True).start()


def _pump():
    global _cmd_busy
    while True:
        with LOCK:
            if not _cmd_q:
                _cmd_busy = False
                return
            cmd, tries, grp = _cmd_q.pop(0)
        ok = _transmit(cmd, tries)
        if not ok and grp is not None:
            with LOCK:
                _cmd_q[:] = [it for it in _cmd_q if it[2] != grp]
                a = S["assign"]
                b = beacon_by_id(a) if a is not None else None
                if b is not None and b.get("grp") == grp:
                    b["status"] = "NEW"
                    S["assign"] = None
            log("Briefing INTERROMPU (pas d'accuse pour %s) : route incomplete, STOP envoye a l'Executor" % cmd, "err")
            _transmit("STOP", 12)


# ------------------------------------------------------------------ port serie
def find_port():
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    cands = list(list_ports.comports())
    for p in cands:
        d = ("%s %s" % (p.description, p.manufacturer)).lower()
        if "seeed" in d or "samd" in d or "arduino" in d:
            return p.device
    return cands[0].device if len(cands) == 1 else None


def serial_loop(port_arg):
    global SER
    try:
        import serial
    except ImportError:
        import subprocess                                          # installe pyserial pour CE python-ci
        log("pyserial manquant : installation pour %s ..." % sys.executable, "info")
        subprocess.call([sys.executable, "-m", "pip", "install", "pyserial"])
        try:
            import serial
        except ImportError:
            log("ECHEC : lancer a la main :  \"%s\" -m pip install pyserial" % sys.executable, "err")
            return
    buf = b""
    while True:
        port = port_arg if port_arg != "auto" else find_port()
        if not port:
            with LOCK:
                S["radio"]["connected"] = False
            if not getattr(serial_loop, "warned", False):
                serial_loop.warned = True
                try:
                    from serial.tools import list_ports
                    lst = ", ".join("%s (%s)" % (q.device, q.description) for q in list_ports.comports()) or "aucun"
                except ImportError:
                    lst = "?"
                log("Seeeduino du PC non trouvee automatiquement. Ports vus : %s -> relance avec --port COMx" % lst, "err")
            time.sleep(2)
            continue
        try:
            ser = serial.Serial(port, 115200, timeout=0.2)
        except Exception as ex:                                   # noqa: BLE001
            with LOCK:
                S["radio"].update(connected=False, port=port)
            log("Port %s indisponible (%s) - nouvel essai..." % (port, str(ex)[:60]), "err")
            time.sleep(2)
            continue
        with SER_LOCK:
            SER = ser
        with LOCK:
            S["radio"].update(connected=True, port=port)
        log("Radio du PC connectee sur %s" % port, "ok")
        buf = b""
        try:
            while True:
                data = ser.read(256)
                if data:
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        on_line(line.decode("utf-8", "replace"))
        except Exception as ex:                                   # noqa: BLE001
            log("Port serie perdu : %s" % str(ex)[:60], "err")
        with SER_LOCK:
            SER = None
        with LOCK:
            S["radio"]["connected"] = False
        time.sleep(1)


# ------------------------------------------------------------------ mode demo (robots simules)
class Demo:
    """Writer et Executor simules : de quoi tester la page et filmer sans materiel."""

    def __init__(self):
        self.wx = self.wy = 0.0
        self.ex = self.ey = 0.0
        self.ecap = 0.0
        self.etat = "ARRET"
        self.target = None
        self.wps = []
        self.t0 = time.time()
        self.beacons_done = set()
        self.path = [(0, 0), (150, 0), (300, 0), (300, 100), (300, 200), (200, 200), (100, 200)]
        self.lock = threading.Lock()
        threading.Thread(target=self.run, daemon=True).start()

    def on_command(self, line):
        p = line.split(",")
        if len(p) < 3 or p[0] != "#C":
            return
        threading.Timer(0.35, lambda: on_line("#A,%s,R-62" % p[1])).start()
        name = p[2]
        with self.lock:
            if name == "GOTO" and len(p) >= 5:
                self.wps = []
                self.target = (float(p[3]), float(p[4]))
                self.etat = "ROUTE"
            elif name == "CLEAR":
                self.wps, self.target, self.etat = [], None, "ARRET"
            elif name == "WP":
                v = [float(x) for x in p[3:]]
                self.wps += [(v[i], v[i + 1]) for i in range(0, len(v) - 1, 2)]
                if self.target is None and self.wps:
                    self.target = self.wps.pop(0)
                    self.etat = "ROUTE"
            elif name == "GO":
                if self.wps:
                    self.target = self.wps.pop(0)
                    self.etat = "ROUTE"
            elif name in ("STOP", "ZERO"):
                self.wps, self.target, self.etat = [], None, "ARRET"
                if name == "ZERO":
                    self.ex = self.ey = 0
            elif name == "HOME":
                self.wps = []
                self.target = (0.0, 0.0)
                self.etat = "ROUTE"

    def run(self):
        last_t = last_s = 0.0
        on_line("$E,DEPART")
        events = [(6, "HUMAN", 220, 120, 78, [(0, 0), (150, 0), (220, 0), (220, 120)]),
                  (14, "FIRE", 300, 190, 71, [(0, 0), (300, 0), (300, 190)]),
                  (24, "ANIMAL", 110, 190, 66, [(0, 0), (40, 0), (80, 0), (120, 0), (150, 0), (150, 50), (150, 100),
                                                (150, 150), (150, 190), (110, 190)])]
        while True:
            time.sleep(0.2)
            t = time.time() - self.t0
            # Writer : suit un parcours
            seg = min(int(t / 5), len(self.path) - 2)
            f = min(1.0, (t - seg * 5) / 5)
            ax, ay = self.path[seg]
            bx, by = self.path[seg + 1]
            self.wx, self.wy = ax + (bx - ax) * f, ay + (by - ay) * f
            if t > (len(self.path) - 1) * 5:
                self.wx, self.wy = self.path[-1]
            # Executor : va vers la cible a 25 cm/s
            with self.lock:
                if self.target:
                    dx, dy = self.target[0] - self.ex, self.target[1] - self.ey
                    d = math.hypot(dx, dy)
                    if d < 6:
                        if self.wps:
                            self.target = self.wps.pop(0)
                        else:
                            self.target = None
                            self.etat = "ARRIVE"
                    else:
                        st = min(d, 5.0)
                        self.ex += dx / d * st
                        self.ey += dy / d * st
                        self.ecap = math.degrees(math.atan2(dy, dx))
            if time.time() - last_t > 1.5:
                last_t = time.time()
                on_line("$T,FOLLOW,40,300,0,50,%d,%d,0,R-58" % (self.wx, self.wy))
                for i, (te, ty, x, y, c, path) in enumerate(events):
                    if t > te and i not in self.beacons_done:
                        self.beacons_done.add(i)
                        on_line("$B,%d,%s,%d,%d,%d,%d,R-60" % (i + 1, ty, x, y, c, int(t)))
                        chunks = [path[k:k + 8] for k in range(0, len(path), 8)]
                        for rnd in range(2):                      # comme le vrai Writer : 2 passages, un paquet perdu au premier
                            for sq, ch in enumerate(chunks, 1):
                                if rnd == 0 and sq == 1 and len(chunks) > 1 and i == 2:
                                    continue                       # demo : on "perd" le paquet 1 du premier passage
                                msg = "$P,%d,%d,%d,%s,R-60" % (i + 1, sq, len(chunks), ",".join("%d,%d" % q for q in ch))
                                threading.Timer(0.7 * (rnd * len(chunks) + sq), on_line, args=(msg,)).start()
            if time.time() - last_s > 1.0:
                last_s = time.time()
                tx, ty2 = self.target if self.target else (0, 0)
                on_line("#S,%s,%d,%d,%d,%d,%d,%d,R-61" % (self.etat, self.ex, self.ey, self.ecap,
                                                          (1 + len(self.wps)) if self.target else 0, tx, ty2))
                on_line("// HB tx=%d fail=0 rx=%d" % (int(t), int(t)))


# ------------------------------------------------------------------ HTTP
def geojson():
    feats = []
    def pt(name, props, x, y):
        g = to_gps(x, y)
        if g:
            feats.append({"type": "Feature", "properties": dict(props, name=name),
                          "geometry": {"type": "Point", "coordinates": [g[1], g[0]]}})
    with LOCK:
        pt("Porte (0,0)", {"kind": "entree"}, 0, 0)
        for b in S["beacons"]:
            pt("%s #%d" % (b["type"], b["id"]), {"kind": "balise", "type": b["type"], "conf": b["conf"],
               "ecrite": time.strftime("%H:%M:%S", time.localtime(b["t"])), "etat": freshness(b)}, b["x"], b["y"])
        for k in ("writer", "executor"):
            r = S[k]
            pt(k, {"kind": "robot"}, r["x"], r["y"])
            line = [to_gps(p[0], p[1]) for p in r["trail"]]
            if len(line) > 1 and line[0]:
                feats.append({"type": "Feature", "properties": {"name": k + " trajet"},
                              "geometry": {"type": "LineString", "coordinates": [[g[1], g[0]] for g in line]}})
    return {"type": "FeatureCollection", "features": feats}


def snapshot():
    now = time.time()
    with LOCK:
        d = json.loads(json.dumps(S))
    d["now"] = now
    for k in ("writer", "executor"):
        d[k]["gps"] = to_gps(d[k]["x"], d[k]["y"])
    for b in d["beacons"]:
        b["gps"] = to_gps(b["x"], b["y"])
        b["age"] = int(now - b["t"])
        b["fresh"] = freshness(b, now)
    d["pending"] = len(_pending) + len(_cmd_q)
    return d


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/api/state"):
            return self._send(200, snapshot())
        if self.path.startswith("/api/geojson"):
            return self._send(200, geojson())
        if self.path in ("/", "/index.html"):
            try:
                with open(os.path.join(HERE, "poste_commande.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html")
            except OSError:
                return self._send(500, "poste_commande.html introuvable a cote de poste_commande.py", "text/plain")
        self._send(404, {"error": "not found"})

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self._send(400, {"error": "json"})
        if self.path == "/api/cmd":
            cmd = str(body.get("cmd", "")).strip()
            allowed = ("STOP", "HOME", "ZERO", "PING", "GOTO", "FWD", "TURN", "SPEED", "FOLLOW")
            if not cmd or cmd.split(",")[0] not in allowed:
                return self._send(400, {"error": "commande refusee"})
            with LOCK:
                if cmd.split(",")[0] in ("STOP", "HOME"):
                    S["assign"] = None
            send_cmd(cmd)
            return self._send(200, {"ok": True})
        if self.path == "/api/approve":
            with LOCK:
                ok = dispatch(int(body.get("id", -1)))
            return self._send(200, {"ok": ok})
        if self.path in ("/api/ignore", "/api/done"):
            with LOCK:
                b = beacon_by_id(int(body.get("id", -1)))
                if b:
                    b["status"] = "IGNORED" if self.path.endswith("ignore") else "DONE"
                    if S["assign"] == b["id"]:
                        S["assign"] = None
                    log("Balise #%d : %s" % (b["id"], b["status"]), "info")
            return self._send(200, {"ok": bool(b)})
        if self.path == "/api/frame":
            try:
                lat, lon, hd = float(body["lat"]), float(body["lon"]), float(body.get("heading", 0)) % 360
                assert -90 <= lat <= 90 and -180 <= lon <= 180
            except (KeyError, ValueError, AssertionError):
                return self._send(400, {"error": "lat/lon/cap invalides"})
            with LOCK:
                S["frame"].update(lat=lat, lon=lon, heading=hd)
                log("Repere GPS : porte = %.6f, %.6f ; axe x au cap %.0f deg" % (lat, lon, hd), "ok")
            return self._send(200, {"ok": True})
        if self.path == "/api/auto":
            with LOCK:
                S["auto"] = bool(body.get("on"))
                log("Mode automatique : %s" % ("OUI" if S["auto"] else "non"), "info")
            return self._send(200, {"ok": True})
        if self.path == "/api/reset":
            with LOCK:
                S["beacons"].clear()
                S["assign"] = None
                S["writer"]["trail"].clear()
                S["executor"]["trail"].clear()
                log("Carte remise a zero", "info")
            return self._send(200, {"ok": True})
        self._send(404, {"error": "not found"})


def local_ips():
    ips = set()
    try:
        for ai in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(ai[4][0])
    except OSError:
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return sorted(i for i in ips if not i.startswith("127."))


def main():
    global DEMO
    ap = argparse.ArgumentParser(description="Poste de commandement Living Map")
    ap.add_argument("--port", default="auto", help="port serie de la Seeeduino du PC (ex. COM5) ; auto = detection")
    ap.add_argument("--http", type=int, default=8090, help="port web (defaut 8090)")
    ap.add_argument("--demo", action="store_true", help="robots simules, sans materiel")
    ap.add_argument("--lat", type=float, help="latitude GPS de la porte (position de la camionnette)")
    ap.add_argument("--lon", type=float, help="longitude GPS de la porte")
    ap.add_argument("--heading", type=float, default=0.0, help="cap compas de l'axe x du robot au depart (0 = nord, 90 = est)")
    a = ap.parse_args()
    if a.lat is not None and a.lon is not None:
        S["frame"].update(lat=a.lat, lon=a.lon, heading=a.heading % 360)
    elif a.demo:
        S["frame"].update(lat=36.8065, lon=10.1815, heading=90.0)   # valeurs de DEMO uniquement
    if a.demo:
        DEMO = Demo()
        S["radio"].update(connected=True, port="DEMO")
        log("MODE DEMO : robots simules", "info")
    else:
        threading.Thread(target=serial_loop, args=(a.port,), daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", a.http), H)
    print("\n=== Poste de commandement pret ===")
    print("Sur ce PC      : http://localhost:%d" % a.http)
    for ip in local_ips():
        print("Sur le telephone: http://%s:%d   (meme Wi-Fi que le PC)" % (ip, a.http))
    print("Ctrl+C pour arreter\n")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
