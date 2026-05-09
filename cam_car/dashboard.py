"""
dashboard.py
────────────
Real-time operator dashboard served by the Raspberry Pi edge server.
Access from any device on the local network: http://<pi-ip>:5000

Shows:
  • Live annotated camera feed (MJPEG relay)
  • Node health: smartphone stream FPS, ESP32 comm protocol
  • FSM state + colour coding
  • Hemisphere obstacle indicators (L / R)
  • Manual override commands (stop / resume / nudge)
"""

from __future__ import annotations

import logging
import threading
import time
from typing import TYPE_CHECKING

import cv2
from flask import Flask, Response, jsonify, render_template_string, request

import config

if TYPE_CHECKING:
    from navigation import Navigation

logger = logging.getLogger(__name__)
app    = Flask(__name__)

_nav_ref   = None
_cam_fps   = 0.0
_frame_jpg: bytes | None = None
_frame_lock = threading.Lock()


def set_context(nav, capture) -> None:
    global _nav_ref, _cam_fps
    _nav_ref = nav
    def _fps_updater():
        global _cam_fps
        while True:
            _cam_fps = capture.fps
            time.sleep(1.0)
    threading.Thread(target=_fps_updater, daemon=True).start()


def push_frame(frame) -> None:
    global _frame_jpg
    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 72])
    if ok:
        with _frame_lock:
            _frame_jpg = buf.tobytes()


def _gen():
    while True:
        with _frame_lock:
            data = _frame_jpg
        if data:
            yield b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n"
        time.sleep(1 / 30)


@app.route("/")
def index():
    return render_template_string(HTML)

@app.route("/video_feed")
def video_feed():
    return Response(_gen(), mimetype="multipart/x-mixed-replace; boundary=f")

@app.route("/telemetry")
def telemetry():
    if _nav_ref is None:
        return jsonify({"error": "not ready"})
    data = dict(_nav_ref.telemetry)
    data["cam_fps"]    = round(_cam_fps, 1)
    data["protocol"]   = config.COMM_PROTOCOL.upper()
    data["esp32_ip"]   = config.ESP32_IP
    return jsonify(data)

@app.route("/cmd", methods=["POST"])
def cmd():
    if _nav_ref is None:
        return jsonify({"ok": False})
    c = request.json.get("c", "")
    if   c == "stop":   _nav_ref.halt()
    elif c == "resume": _nav_ref.resume()
    return jsonify({"ok": True, "state": _nav_ref.state.name})


HTML = """<!DOCTYPE html>
<html lang="en"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>IoT Bot — Edge Server Dashboard</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#080c10;color:#d4dce8;font-family:monospace;padding:14px}
h1{font-size:.9rem;letter-spacing:3px;text-transform:uppercase;color:#4a9eff;margin-bottom:12px}
.grid{display:grid;grid-template-columns:1fr 300px;gap:12px}
img{width:100%;border-radius:6px;border:1px solid #1e2830}
.card{background:#0e1520;border:1px solid #1e2830;border-radius:6px;padding:12px;margin-bottom:10px}
.card h2{font-size:.65rem;letter-spacing:2px;text-transform:uppercase;color:#4a6a8a;margin-bottom:8px}
.row{display:flex;justify-content:space-between;align-items:center;padding:3px 0;border-bottom:1px solid #121a24;font-size:.8rem}
.row:last-child{border:none}
.val{color:#4a9eff;font-weight:600}
.ok{color:#22c55e}.warn{color:#f59e0b}.err{color:#ef4444}
.hem{display:flex;gap:8px;margin-top:8px}
.hem-box{flex:1;border-radius:4px;border:1px solid #1e2830;padding:6px;text-align:center;font-size:.75rem;transition:background .3s}
.hem-box.clear{background:#0a1f14;color:#22c55e;border-color:#22c55e40}
.hem-box.blocked{background:#1f0a0a;color:#ef4444;border-color:#ef444440}
.btns{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-top:8px}
button{background:#0e1520;border:1px solid #1e2830;color:#d4dce8;border-radius:4px;
       padding:7px 4px;cursor:pointer;font-size:.75rem;font-family:monospace}
button:hover{background:#1e2830}
button.stop-btn{border-color:#ef444460;color:#ef4444}
button.go-btn{border-color:#22c55e60;color:#22c55e}
.node-row{display:flex;gap:6px;margin-bottom:10px}
.node{flex:1;background:#0e1520;border:1px solid #1e2830;border-radius:6px;padding:8px;text-align:center;font-size:.7rem}
.node .label{color:#4a6a8a;letter-spacing:1px;text-transform:uppercase;margin-bottom:4px}
.node .status{font-size:.85rem;font-weight:600}
</style></head><body>
<h1>&#9632; Distributed IoT Bot &mdash; Edge Dashboard</h1>
<div class="node-row">
  <div class="node"><div class="label">Node 1 — Camera</div><div class="status ok" id="n1">Smartphone</div></div>
  <div class="node"><div class="label">Node 2 — Compute</div><div class="status ok">RPi 4 (this)</div></div>
  <div class="node"><div class="label">Node 3 — Actuator</div><div class="status" id="n3">ESP32</div></div>
  <div class="node"><div class="label">Protocol</div><div class="status" id="proto">—</div></div>
</div>
<div class="grid">
  <img src="/video_feed" alt="Live camera">
  <div>
    <div class="card">
      <h2>FSM State</h2>
      <div class="row"><span>State</span><span class="val" id="fsm">—</span></div>
      <div class="row"><span>Path found</span><span class="val" id="path">—</span></div>
      <div class="row"><span>Path error</span><span class="val" id="perr">—</span></div>
      <div class="row"><span>Detour step</span><span class="val" id="dstep">—</span></div>
      <div class="row"><span>Clear side</span><span class="val" id="clear">—</span></div>
    </div>
    <div class="card">
      <h2>Hemisphere obstacles</h2>
      <div class="hem">
        <div class="hem-box" id="hem-l">LEFT<br><span id="hl-val">—</span></div>
        <div class="hem-box" id="hem-r">RIGHT<br><span id="hr-val">—</span></div>
      </div>
    </div>
    <div class="card">
      <h2>Motor commands → ESP32</h2>
      <div class="row"><span>Left wheel</span><span class="val" id="ml">—</span></div>
      <div class="row"><span>Right wheel</span><span class="val" id="mr">—</span></div>
      <div class="row"><span>Cam stream FPS</span><span class="val" id="fps">—</span></div>
    </div>
    <div class="card">
      <h2>Manual override</h2>
      <div class="btns">
        <button class="stop-btn" onclick="send('stop')">&#9632; STOP</button>
        <button class="go-btn"   onclick="send('resume')">&#9654; Resume</button>
      </div>
    </div>
  </div>
</div>
<script>
const stateColor={FOLLOW_PATH:'ok',AVOID_OBSTACLE:'warn',RECOVERING:'val',PATH_LOST:'err',STOPPED:''};
function send(c){fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({c})})}
function poll(){
  fetch('/telemetry').then(r=>r.json()).then(d=>{
    document.getElementById('fsm').textContent=d.state||'—';
    document.getElementById('fsm').className='val '+(stateColor[d.state]||'');
    document.getElementById('path').textContent=d.path?'YES':'NO';
    document.getElementById('path').className='val '+(d.path?'ok':'err');
    document.getElementById('perr').textContent=d.path_error!=null?d.path_error:'—';
    document.getElementById('dstep').textContent=d.detour_step!=null?d.detour_step:'—';
    document.getElementById('clear').textContent=d.clear_side||'—';
    const lp=d.obs_left||0, rp=d.obs_right||0;
    const hl=document.getElementById('hem-l'), hr=document.getElementById('hem-r');
    hl.className='hem-box '+(lp>0.05?'blocked':'clear');
    hr.className='hem-box '+(rp>0.05?'blocked':'clear');
    document.getElementById('hl-val').textContent=(lp*100).toFixed(1)+'%';
    document.getElementById('hr-val').textContent=(rp*100).toFixed(1)+'%';
    document.getElementById('ml').textContent=(d.cmd_l||0).toFixed(1)+'%';
    document.getElementById('mr').textContent=(d.cmd_r||0).toFixed(1)+'%';
    document.getElementById('fps').textContent=(d.cam_fps||0)+'fps';
    document.getElementById('n1').textContent='Streaming '+d.cam_fps+'fps';
    document.getElementById('n3').textContent=d.esp32_ip||'ESP32';
    document.getElementById('proto').textContent=d.protocol||'—';
  }).catch(()=>{});
}
setInterval(poll,250); poll();
</script></body></html>
"""


def run_dashboard(nav, capture) -> None:
    set_context(nav, capture)
    t = threading.Thread(
        target=lambda: app.run(
            host=config.DASHBOARD_HOST,
            port=config.DASHBOARD_PORT,
            debug=False,
            use_reloader=False,
        ),
        name="Dashboard", daemon=True,
    )
    t.start()
    logger.info("Dashboard → http://0.0.0.0:%d", config.DASHBOARD_PORT)
