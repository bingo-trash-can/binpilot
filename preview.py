"""Local camera monitor. Encoding runs in the browser request thread."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import json
from tuning import FORM
import time
from pathlib import Path

import cv2


PAGE = b"""<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>BinPilot vision</title><style>body{background:#10191c;color:#eef6f2;font:16px system-ui;
max-width:1280px;margin:3vw auto;padding:0 16px}img{width:100%;min-height:80px}
small{color:#acbec3}label{display:inline-block;width:310px;margin:8px}input,select{width:150px}input[type=checkbox]{width:auto}input[list]{width:280px}button{cursor:pointer}summary{cursor:pointer;padding:12px 0}button{padding:10px}pre{white-space:pre-wrap}</style><h1>BinPilot vision</h1><p>Amber boxes show motion candidates.
Green boxes show the selected stereo pair. Range is measured from the bin origin.</p>
<pre id="telemetry"></pre><details><summary>Recent packet log</summary><pre id="packets"></pre></details><img id="live" alt="Waiting for camera frames"><small id="status">Connecting...</small><div id="tune-placeholder"></div>
<script>const img=document.getElementById('live'),statusText=document.getElementById('status');
let refreshCount=0,refreshAt=performance.now(),refreshFps=0;
function refresh(){img.src='/frame.jpg?t='+Date.now()}img.onload=()=>{refreshCount++;if(performance.now()-refreshAt>=1000){refreshFps=refreshCount*1000/(performance.now()-refreshAt);refreshCount=0;refreshAt=performance.now()}statusText.textContent='Live | browser refresh '+refreshFps.toFixed(1)+' fps';
setTimeout(refresh,40)};img.onerror=()=>{statusText.textContent='Waiting for fresh camera frames';
img.removeAttribute('src');setTimeout(refresh,400)};refresh();
async function stats(){try{const r=await fetch('/status');const d=await r.json();
const timing=d.camera_timing||{};
document.getElementById('telemetry').textContent=[
(d.mode||'Starting')+' | '+(d.state||d.reason||''),
'Processing '+(d.performance?.processing_fps??'--')+' pairs/s | vision '+(d.performance?.vision_ms??'--')+' ms | serial '+(d.performance?.serial_ms??'--')+' ms | frame age '+(d.performance?.frame_age_ms??'--')+' ms',
'Command '+JSON.stringify(d.command||{}),
(!d.mode?'No motion feedback yet ':d.mode?.includes('dry-run')?'Assumed stationary feedback ':d.assumed_feedback?.length?'Motion (missing values assumed zero) ':'Measured feedback ')+JSON.stringify(d.measured_body_velocity||[0,0])+' m/s | yaw '+(d.measured_yaw_rate||0)+' deg/s',
'Assumed zero: '+(d.assumed_feedback?.join(', ')||'none'),
'Pairs '+(timing.paired||0)+' | rejected waits '+(timing.timeouts||0)+' | skew '+(timing.skew_ms??'--')+' ms',
d.calibration||''].join('\\n');
document.getElementById('packets').textContent=(d.recent_commands||[]).map(e=>e.mode+' '+JSON.stringify(e.packet)).join('\\n')}catch(e){}
setTimeout(stats,500)}stats();</script>"""


class Preview:
    """Threaded HTTP monitor and optional control API; never writes to VEX directly."""
    def __init__(self, port, tuner=None, host="127.0.0.1", console=None):
        """Start the HTTP listener with a persistent monitor, optional tuner and optional console."""
        self.console = console
        self.latest = None
        self.jpeg_lock = threading.Lock()
        self.jpeg_frame = None
        self.jpeg = None
        self.status = {}
        self.tuner = tuner
        monitor = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split("?")[0]
                if path == "/":
                    page = PAGE.replace(b'<div id="tune-placeholder"></div>', (b"<details><summary>Camera geometry and rotation</summary>"+FORM.encode()+b"</details>") if monitor.tuner else b"")
                    if console:
                        page = page.replace(b"<h1>BinPilot vision</h1>", console.page.encode())
                    content, mime = page, "text/html"
                elif path == "/console.js" and console:
                    content, mime = (Path(__file__).resolve().parent / 'web' / 'console.js').read_bytes(), 'application/javascript'
                elif path == "/status":
                    content, mime = json.dumps(dict(monitor.status, **(console.status() if console else {})), allow_nan=False).encode(), "application/json"
                elif path == "/devices" and console:
                    content, mime = json.dumps(console.devices()).encode(), "application/json"
                elif path == "/settings" and monitor.tuner:
                    content, mime = json.dumps(monitor.tuner.settings()).encode(), "application/json"
                elif path == "/frame.jpg":
                    frame = monitor.latest
                    if frame is None or time.monotonic() - frame[0] > .6:
                        self.send_error(503)
                        return
                    with monitor.jpeg_lock:
                        if monitor.jpeg_frame != frame[0]:
                            monitor.jpeg = monitor.encode(*frame[1:])
                            monitor.jpeg_frame = frame[0]
                        content, mime = monitor.jpeg, "image/jpeg"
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
                if self.path not in ("/settings", "/control", "/connect", "/disconnect", "/limits", "/start") or (self.path == "/settings" and not monitor.tuner) or (self.path != "/settings" and not console):
                    self.send_error(404)
                    return
                if self.headers.get("X-BinPilot") != "tuning":
                    self.send_error(403)
                    return
                try:
                    size = int(self.headers.get("Content-Length", 0))
                    if not 0 < size < 8192:
                        raise ValueError("Invalid request length")
                    data = json.loads(self.rfile.read(size))
                    if not isinstance(data, dict):
                        raise ValueError('Expected a JSON object')
                    if self.path == '/settings':
                        if console:
                            console.stop_motion()
                        response = monitor.tuner.update(data)
                    else:
                        response = console.handle(self.path, data)
                    code = 200
                except (ValueError, KeyError, TypeError, OSError) as exc:
                    response, code = {"error": str(exc)}, 400
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(json.dumps(response).encode())

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def publish(self, images, boxes, match, status):
        """Replace the latest frame snapshot; JPEG encoding is deferred to browser requests."""
        self.latest = time.monotonic(), images, boxes, match, status

    @staticmethod
    def encode(images, boxes, match, status):
        """Draw motion/stereo boxes and range on camera tiles and encode a side-by-side JPEG."""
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
        combined = cv2.hconcat(tiles)
        if combined.shape[1] > 960:
            combined = cv2.resize(combined, (960, round(combined.shape[0]*960/combined.shape[1])), interpolation=cv2.INTER_AREA)
        return cv2.imencode(".jpg", combined, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()

    def close(self):
        """Stop and close the HTTP server."""
        self.server.shutdown()
        self.server.server_close()
