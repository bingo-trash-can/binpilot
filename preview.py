"""Local camera monitor. Encoding runs in the browser request thread."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import json
from tuning import FORM
import time

import cv2


PAGE = b"""<!doctype html><meta name="viewport" content="width=device-width">
<title>BinPilot vision</title><style>body{background:#10191c;color:#eef6f2;font:16px system-ui;
max-width:1280px;margin:3vw auto;padding:0 16px}img{width:100%;min-height:80px}
small{color:#acbec3}label{display:inline-block;width:310px;margin:8px}input,select{width:110px}button{padding:10px}pre{white-space:pre-wrap}</style><h1>BinPilot vision</h1><p>Amber boxes show motion candidates.
Green boxes show the selected stereo pair. Range is measured from the bin origin.</p>
<pre id="telemetry"></pre><details><summary>Recent packet log</summary><pre id="packets"></pre></details><div id="tune-placeholder"></div><img id="live" alt="Waiting for camera frames"><small id="status">Connecting...</small>
<script>const img=document.getElementById('live'),statusText=document.getElementById('status');
function refresh(){img.src='/frame.jpg?t='+Date.now()}img.onload=()=>{statusText.textContent='Live';
setTimeout(refresh,40)};img.onerror=()=>{statusText.textContent='Waiting for fresh camera frames';
img.removeAttribute('src');setTimeout(refresh,400)};refresh();
async function stats(){try{const r=await fetch('/status');const d=await r.json();
const timing=d.camera_timing||{};
document.getElementById('telemetry').textContent=[
(d.mode||'Starting')+' | '+(d.state||d.reason||''),
'Command '+JSON.stringify(d.command||{}),
(d.mode?.includes('dry-run')?'Assumed stationary feedback ':'Measured feedback ')+JSON.stringify(d.measured_body_velocity||[0,0])+' m/s | yaw '+(d.measured_yaw_rate||0)+' deg/s',
'Pairs '+(timing.paired||0)+' | rejected waits '+(timing.timeouts||0)+' | skew '+(timing.skew_ms??'--')+' ms',
d.calibration||''].join('\\n');
document.getElementById('packets').textContent=(d.recent_commands||[]).map(e=>e.mode+' '+JSON.stringify(e.packet)).join('\\n')}catch(e){}
setTimeout(stats,500)}stats();</script>"""


class Preview:
    def __init__(self, port, tuner=None):
        self.latest = None
        self.status = {}
        self.tuner = tuner
        monitor = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split("?")[0]
                if path == "/":
                    page = PAGE.replace(b'<div id="tune-placeholder"></div>', FORM.encode() if tuner else b"")
                    content, mime = page, "text/html"
                elif path == "/status":
                    content, mime = json.dumps(monitor.status, allow_nan=False).encode(), "application/json"
                elif path == "/settings" and tuner:
                    content, mime = json.dumps(tuner.settings()).encode(), "application/json"
                elif path == "/frame.jpg":
                    frame = monitor.latest
                    if frame is None or time.monotonic() - frame[0] > .6:
                        self.send_error(503)
                        return
                    content, mime = monitor.encode(*frame[1:]), "image/jpeg"
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", mime)
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(content)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_POST(self):
                if self.path != "/settings" or not tuner:
                    self.send_error(404)
                    return
                if self.headers.get("X-BinPilot") != "tuning":
                    self.send_error(403)
                    return
                try:
                    size = int(self.headers.get("Content-Length", 0))
                    if not 0 < size < 8192:
                        raise ValueError("Invalid request length")
                    response = tuner.update(json.loads(self.rfile.read(size)))
                    code = 200
                except (ValueError, KeyError, TypeError, OSError) as exc:
                    response, code = {"error": str(exc)}, 400
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(json.dumps(response).encode())

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def publish(self, images, boxes, match, status):
        self.latest = time.monotonic(), images, boxes, match, status

    @staticmethod
    def encode(images, boxes, match, status):
        tiles = []
        for i, (image, blobs) in enumerate(zip(images, boxes)):
            tile = image.copy()
            for blob in blobs:
                selected = match and blob == match[i]
                color = (80, 245, 100) if selected else (40, 185, 245)
                x, y, w, h = blob.box
                cv2.rectangle(tile, (x, y), (x+w-1, y+h-1), color, 2)
                if selected:
                    cv2.putText(tile, f"{match[2]:.2f} m", (x, max(16, y-5)),
                                cv2.FONT_HERSHEY_SIMPLEX, .5, color, 2)
            title = ("LEFT", "RIGHT")[i] if len(images) == 2 else "CAMERA"
            cv2.rectangle(tile,(0,0),(tile.shape[1],26),(28,33,32),-1)
            cv2.putText(tile, f"{title}   {status}", (8,18), cv2.FONT_HERSHEY_SIMPLEX,
                        .45, (235,245,240), 1, cv2.LINE_AA)
            tiles.append(tile)
        height = max(tile.shape[0] for tile in tiles)
        tiles = [cv2.copyMakeBorder(tile, 0, height-tile.shape[0], 0, 0,
                                  cv2.BORDER_CONSTANT, value=(20, 25, 28)) for tile in tiles]
        return cv2.imencode(".jpg", cv2.hconcat(tiles))[1].tobytes()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
