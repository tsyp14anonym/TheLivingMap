#!/usr/bin/env python3
"""
The Living Map - Writer vision node (Raspberry Pi 5, 1 GB RAM)

 camera -> YOLO (ONNX, OpenCV DNN, 320 px) -> HUMAN / ANIMAL
        -> colour+flicker fire detector      -> FIRE
        -> confirmed event -> USB serial -> Arduino Mega (Writer) -> Seeeduino LoRa -> radio

 Live page (local network only):  http://<pi-ip>:8080
   buttons on the page inject simulated HUMAN / ANIMAL / FIRE events, so the whole chain
   (Pi -> Mega -> LoRa) can be tested without anything in front of the camera.

 Run:   python3 detector.py                (Pi camera, auto-detects the Mega on /dev/ttyACM*)
        python3 detector.py --source 0     (USB webcam)    --image test.jpg  (still image)
        python3 detector.py --no-serial    (vision only)
"""
import argparse, glob, json, os, sys, threading, time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import cv2
import numpy as np

try:
    import serial
except ImportError:
    serial = None

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------- classes (COCO ids) ----------------
HUMAN_IDS = {0: "person"}
ANIMAL_IDS = {14: "bird", 15: "cat", 16: "dog", 17: "horse", 18: "sheep", 19: "cow",
              20: "elephant", 21: "bear", 22: "zebra", 23: "giraffe"}
WANTED = {**HUMAN_IDS, **ANIMAL_IDS}
COLORS = {"HUMAN": (80, 220, 80), "ANIMAL": (255, 160, 40), "FIRE": (40, 90, 255)}


def checksum(body: str) -> str:
    c = 0
    for ch in body.encode():
        c ^= ch
    return "%02X" % c


class Yolo:
    """YOLOv8n / YOLO11n exported to ONNX (output 1 x 84 x N), run with OpenCV DNN."""

    def __init__(self, path, size=320, conf_human=0.45, conf_animal=0.45, nms=0.45):
        self.net = cv2.dnn.readNetFromONNX(path)
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        self.size, self.nms = size, nms
        self.ids = np.array(sorted(WANTED))
        self.thr = np.array([conf_human if i in HUMAN_IDS else conf_animal for i in self.ids])

    def __call__(self, bgr):
        h, w = bgr.shape[:2]
        r = self.size / max(h, w)
        nh, nw = int(round(h * r)), int(round(w * r))
        img = cv2.resize(bgr, (nw, nh))
        canvas = np.full((self.size, self.size, 3), 114, np.uint8)
        dy, dx = (self.size - nh) // 2, (self.size - nw) // 2
        canvas[dy:dy + nh, dx:dx + nw] = img
        blob = cv2.dnn.blobFromImage(canvas, 1 / 255.0, (self.size, self.size), swapRB=True)
        self.net.setInput(blob)
        out = self.net.forward()[0]            # (84, N)
        out = out.T                            # (N, 84)
        scores = out[:, 4:][:, self.ids]       # only person + animals
        best = scores.argmax(1)
        conf = scores[np.arange(len(scores)), best]
        keep = conf >= self.thr[best]
        if not keep.any():
            return []
        out, best, conf = out[keep], best[keep], conf[keep]
        cx, cy, bw, bh = out[:, 0], out[:, 1], out[:, 2], out[:, 3]
        x = ((cx - bw / 2 - dx) / r)
        y = ((cy - bh / 2 - dy) / r)
        boxes = np.stack([x, y, bw / r, bh / r], 1)
        idx = cv2.dnn.NMSBoxes(boxes.tolist(), conf.tolist(), 0.2, self.nms)
        res = []
        for i in np.array(idx).flatten():
            cid = int(self.ids[best[i]])
            bx, by, bw_, bh_ = boxes[i]
            res.append({"type": "HUMAN" if cid in HUMAN_IDS else "ANIMAL", "name": WANTED[cid],
                        "conf": float(conf[i]),
                        "box": (int(max(0, bx)), int(max(0, by)), int(min(w, bx + bw_)), int(min(h, by + bh_)))})
        return res


class FireDetector:
    """Camera-only fire cue: bright orange/yellow pixels that flicker between frames.
    Not a certified detector - good enough for the demo (candle, lighter, fire video on a screen)."""

    def __init__(self, min_ratio=0.004, max_ratio=0.5, min_flicker=0.08):
        self.prev = None
        self.min_ratio, self.max_ratio, self.min_flicker = min_ratio, max_ratio, min_flicker

    def __call__(self, bgr):
        small = cv2.resize(bgr, (160, 120))
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 110, 200), (35, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        ratio = float(mask.mean() / 255.0)
        flicker = 0.0
        if self.prev is not None and mask.any():
            flicker = float(cv2.bitwise_xor(mask, self.prev).mean() / max(mask.mean(), 1e-6))
        self.prev = mask
        ok = self.min_ratio <= ratio <= self.max_ratio and flicker >= self.min_flicker
        box = None
        if ok:
            ys, xs = np.nonzero(mask)
            sx, sy = bgr.shape[1] / 160, bgr.shape[0] / 120
            box = (int(xs.min() * sx), int(ys.min() * sy), int(xs.max() * sx), int(ys.max() * sy))
        return ok, min(0.99, 0.5 + ratio * 8), box


class Link:
    """Forwards detections to the LiDAR server (lidar_server.py, port 8080), which owns the Mega's
    USB serial port and sends  H,TYPE,CONF  to the Writer Mega. Nothing else touches the serial port."""

    def __init__(self, url, enabled=True):
        self.url, self.enabled = url.rstrip("/"), enabled
        self.rx, self.ok = deque(maxlen=30), False
        if not enabled:
            self.rx.append("forwarding disabled (--no-forward)")

    def _post(self, etype, pct, src):
        try:
            import urllib.request
            req = urllib.request.Request("%s/api/event?type=%s&conf=%d&src=%s" % (self.url, etype, pct, src),
                                         data=b"", method="POST")
            with urllib.request.urlopen(req, timeout=3) as r:
                j = json.loads(r.read().decode())
            self.ok = True
            self.rx.append("%s %d%% -> LiDAR server OK, Mega %s" % (etype, pct, "got it" if j.get("sent") else "NOT connected"))
        except Exception as e:                       # noqa
            self.ok = False
            self.rx.append("cannot reach %s : %s" % (self.url, e))

    def send_event(self, etype, conf):
        pct = int(conf * 100)
        if self.enabled:
            threading.Thread(target=self._post, args=(etype, pct, "camera"), daemon=True).start()
        return "H,%s,%d" % (etype, pct)


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg = b""
        self.fps = 0.0
        self.dets = []
        self.log = deque(maxlen=40)
        self.sim = deque()
        self.mega = False

    def note(self, text):
        with self.lock:
            self.log.appendleft(time.strftime("%H:%M:%S ") + text)
        print(text, flush=True)


PAGE = """<!doctype html><meta charset=utf-8><title>Living Map - Writer vision</title>
<style>body{font-family:system-ui;background:#111315;color:#f4f1ea;margin:0;padding:16px}
img{max-width:100%;border:1px solid #2c3036}.row{display:flex;gap:16px;flex-wrap:wrap}
.col{flex:1;min-width:300px}button{background:#ff5a1f;border:0;color:#111;padding:10px 16px;margin:4px 4px 4px 0;font-weight:600;cursor:pointer}
pre{background:#0b0d0f;border:1px solid #2c3036;padding:10px;height:280px;overflow:auto;font-size:13px}
#st{font-family:monospace;color:#b4afa5}</style>
<h2>The Living Map - Writer vision</h2><div class=row><div class=col><img src=/stream.mjpg></div>
<div class=col><div id=st>...</div><p>Simulate an event (goes through the Mega and LoRa):<br>
<button onclick="s('HUMAN')">Human</button><button onclick="s('ANIMAL')">Animal</button><button onclick="s('FIRE')">Fire</button></p>
<b>Events</b><pre id=log></pre><b>From the Mega</b><pre id=mega></pre></div></div>
<script>function s(t){fetch('/sim?type='+t,{method:'POST'})}
async function u(){try{let r=await fetch('/status');let j=await r.json();
st.textContent='FPS '+j.fps.toFixed(1)+'  |  Mega: '+(j.mega?'connected':'NOT connected')+'  |  seen: '+(j.dets.join(', ')||'-');
log.textContent=j.log.join('\\n');mega.textContent=j.rx.join('\\n')}catch(e){}}
setInterval(u,1000);u()</script>"""


def make_handler(state, link):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            p = urlparse(self.path).path
            if p == "/":
                b = PAGE.encode()
                self.send_response(200); self.send_header("Content-Type", "text/html")
                self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
            elif p == "/status":
                with state.lock:
                    j = {"fps": state.fps, "dets": state.dets, "log": list(state.log),
                         "mega": link.ok, "cors": 1, "rx": list(link.rx)[-15:][::-1]}
                b = json.dumps(j).encode()
                self.send_response(200); self.send_header("Access-Control-Allow-Origin", "*"); self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
            elif p == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Access-Control-Allow-Origin", "*"); self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f"); self.end_headers()
                try:
                    while True:
                        with state.lock:
                            jpg = state.jpeg
                        if jpg:
                            self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                            self.wfile.write(jpg); self.wfile.write(b"\r\n")
                        time.sleep(0.1)
                except Exception:
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            u = urlparse(self.path)
            if u.path == "/sim":
                t = parse_qs(u.query).get("type", [""])[0].upper()
                if t in COLORS:
                    state.sim.append(t)
                self.send_response(204); self.end_headers()
            else:
                self.send_error(404)
    return H


def open_camera(args):
    """Returns a function read() -> BGR frame."""
    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            sys.exit("cannot read " + args.image)
        return lambda: img.copy()
    if args.source is None:
        try:
            from picamera2 import Picamera2
            cam = Picamera2()
            cam.configure(cam.create_video_configuration(main={"size": (640, 480), "format": "RGB888"}))
            cam.start()
            time.sleep(1.0)
            return lambda: cam.capture_array()      # "RGB888" is already BGR order for OpenCV
        except Exception as e:                      # noqa
            print("Pi camera not available (%s) - trying /dev/video0" % e)
            args.source = 0
    cap = cv2.VideoCapture(int(args.source) if str(args.source).isdigit() else args.source)
    if not cap.isOpened():
        sys.exit("cannot open video source")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    def read():
        ok, f = cap.read()
        if not ok:
            cap.set(cv2.CAP_PROP_POS_FRAMES, 0)      # loop video files
            ok, f = cap.read()
        return f
    return read


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=os.path.join(HERE, "models", "yolov8n.onnx"))
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--source", help="0 for a USB webcam, or a video file")
    ap.add_argument("--image", help="run on one still image")
    ap.add_argument("--forward", default="http://127.0.0.1:8080", help="LiDAR server that forwards events to the Mega")
    ap.add_argument("--no-forward", action="store_true")
    ap.add_argument("--http", type=int, default=8081)
    ap.add_argument("--confirm", type=int, default=3, help="frames in a row before an event is sent")
    ap.add_argument("--cooldown", type=float, default=6.0, help="seconds between two events of one type")
    ap.add_argument("--human-conf", type=float, default=0.45)
    ap.add_argument("--animal-conf", type=float, default=0.45)
    ap.add_argument("--no-fire", action="store_true")
    ap.add_argument("--max-fps", type=float, default=3.0, help="max detections per second (0 = no limit); lower = cooler Pi")
    ap.add_argument("--threads", type=int, default=2, help="CPU threads used by OpenCV (Pi 5 has 4); lower = cooler Pi")
    ap.add_argument("--selftest", action="store_true", help="process 30 frames, print result, exit")
    args = ap.parse_args()
    cv2.setNumThreads(max(1, args.threads))

    state = State()
    link = Link(args.forward, enabled=not args.no_forward)
    yolo = Yolo(args.model, args.imgsz, args.human_conf, args.animal_conf)
    fire = FireDetector()
    read = open_camera(args)

    if not args.selftest:
        srv = ThreadingHTTPServer(("0.0.0.0", args.http), make_handler(state, link))
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        print("Live page: http://<pi-ip>:%d   (local network only - never forward this port)" % args.http)

    streak = {"HUMAN": 0, "ANIMAL": 0, "FIRE": 0}
    last_sent = {"HUMAN": 0.0, "ANIMAL": 0.0, "FIRE": 0.0}
    t_prev, n = time.time(), 0
    sent_total = 0
    min_dt = 1.0 / args.max_fps if args.max_fps > 0 else 0.0
    last_loop = 0.0
    while True:
        if min_dt:
            wait = min_dt - (time.time() - last_loop)
            if wait > 0:
                time.sleep(wait)                  # laisse le processeur se reposer entre deux analyses
        last_loop = time.time()
        frame = read()
        if frame is None:
            time.sleep(0.05); continue
        t0 = time.time()
        dets = yolo(frame)
        if not args.no_fire:
            ok, fconf, fbox = fire(frame)
            if ok:
                dets.append({"type": "FIRE", "name": "fire", "conf": fconf, "box": fbox})
        seen = {}
        for d in dets:
            if d["type"] not in seen or d["conf"] > seen[d["type"]]["conf"]:
                seen[d["type"]] = d
        for t in streak:
            streak[t] = streak[t] + 1 if t in seen else 0

        events = []
        for t in streak:
            if streak[t] >= args.confirm and time.time() - last_sent[t] >= args.cooldown:
                events.append((t, seen[t]["conf"], "camera"))
        while state.sim:
            events.append((state.sim.popleft(), 0.99, "SIMULATED"))
        for t, c, src in events:
            last_sent[t] = time.time()
            msg = link.send_event(t, c)
            sent_total += 1
            state.note("%s %s conf %.0f%%  ->  Mega: %s" % (src, t, c * 100, msg))

        # annotate + publish
        vis = frame
        for d in dets:
            x1, y1, x2, y2 = d["box"]
            col = COLORS[d["type"]]
            cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
            cv2.putText(vis, "%s %.0f%%" % (d["name"], d["conf"] * 100), (x1, max(14, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
        n += 1
        if time.time() - t_prev >= 1.0:
            fps = n / (time.time() - t_prev); t_prev, n = time.time(), 0
            with state.lock:
                state.fps = fps
        ok, jpg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 70])
        with state.lock:
            state.jpeg = jpg.tobytes()
            state.dets = sorted({"%s %.0f%%" % (d["name"], d["conf"] * 100) for d in dets})
        if args.selftest:
            if sent_total or n >= 30 or args.image:
                print("SELFTEST detections:", [(d["type"], d["name"], round(d["conf"], 2)) for d in dets],
                      "| inference %.0f ms" % ((time.time() - t0) * 1000))
                return
        if args.image:
            time.sleep(0.1)


if __name__ == "__main__":
    main()
