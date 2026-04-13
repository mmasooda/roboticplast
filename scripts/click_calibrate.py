#!/usr/bin/env python3
"""Click-to-calibrate page.

Opens a web page that shows the current camera frame. You click on:
  1. BL corner of the paper (matches the recorded BL touch)
  2. BR corner of the paper
  3. TL corner of the paper
  4. The TCP tip (matches the recorded TABLE touch — arm tool on table surface)

Four 3D↔2D correspondences with known base-frame 3D positions from the
TCP touches. Non-coplanar (TABLE is off the paper plane) → unique PnP solve.

Usage:
  python3 scripts/click_calibrate.py
  # Open browser at http://192.168.3.19:8092/
  # Click 4 points in order, then Submit. Calibration saved automatically.
"""

from __future__ import annotations

import json
import pathlib

import cv2
import numpy as np
import uvicorn
from fastapi import FastAPI, Request
from fastapi.responses import HTMLResponse, JSONResponse, Response

CALIB_DIR = pathlib.Path("/home/orin/work/fr5-vlm-cobot/calibration")

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<title>FR5 click calibrate</title>
<style>
  body{font-family:system-ui;background:#0c0f14;color:#e7eaf0;margin:0;padding:20px}
  canvas{display:block;border:1px solid #2a313d;cursor:crosshair;background:#000}
  #log{margin-top:12px;padding:8px;background:#141820;border-radius:4px;font-family:ui-monospace,monospace;font-size:13px;white-space:pre-wrap;min-height:100px}
  .btn{padding:8px 16px;margin-right:8px;border:0;border-radius:4px;cursor:pointer;font-weight:600}
  .primary{background:#2d5fbf;color:#fff}
  .danger{background:#8a3030;color:#fff}
  .current{color:#ffd36d;font-weight:700}
</style></head><body>
<h2>FR5 click calibrate</h2>
<p>Click <span class="current" id="prompt">BL corner of the paper</span> in the image.</p>
<canvas id="c" width="640" height="480"></canvas>
<div>
  <button class="btn danger" onclick="reset()">Reset</button>
  <button class="btn primary" onclick="submit()">Submit 4 clicks</button>
  <button class="btn" onclick="refresh()">Refresh frame</button>
</div>
<div id="log">(click the 4 labeled points in order)</div>
<script>
const c = document.getElementById('c'), ctx = c.getContext('2d');
const img = new Image();
const log = document.getElementById('log');
const prompt = document.getElementById('prompt');
const labels = ['BL corner of paper', 'BR corner of paper', 'TL corner of paper', 'TCP tip (tool touching table)'];
const colors = ['#ff8080','#80ff80','#80a0ff','#ffe080'];
let clicks = [];
function draw(){
  ctx.drawImage(img, 0, 0, 640, 480);
  clicks.forEach((p, i) => {
    ctx.strokeStyle = colors[i];
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(p.x-10,p.y); ctx.lineTo(p.x+10,p.y); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(p.x,p.y-10); ctx.lineTo(p.x,p.y+10); ctx.stroke();
    ctx.fillStyle = colors[i];
    ctx.font = '13px system-ui';
    ctx.fillText((i+1)+'. '+labels[i], p.x+12, p.y-6);
  });
  prompt.textContent = clicks.length < 4 ? labels[clicks.length] : 'all 4 points set — click Submit';
  log.textContent = clicks.map((p,i)=>`${i+1}. ${labels[i]}: (${p.x}, ${p.y})`).join('\\n') || '(click the 4 labeled points in order)';
}
img.onload = draw;
function refresh(){ img.src = '/frame.jpg?t=' + Date.now(); }
c.addEventListener('click', e => {
  const rect = c.getBoundingClientRect();
  const x = Math.round((e.clientX - rect.left) * c.width / rect.width);
  const y = Math.round((e.clientY - rect.top) * c.height / rect.height);
  if (clicks.length < 4) { clicks.push({x,y}); draw(); }
});
function reset(){ clicks = []; draw(); }
async function submit(){
  if (clicks.length !== 4) { alert('Need all 4 clicks'); return; }
  log.textContent = 'solving...';
  const r = await fetch('/solve', {
    method:'POST', headers:{'Content-Type':'application/json'},
    body: JSON.stringify({clicks})
  });
  const d = await r.json();
  log.textContent = JSON.stringify(d, null, 2);
}
refresh();
</script>
</body></html>"""

app = FastAPI()


@app.get("/")
async def index() -> HTMLResponse:
    return HTMLResponse(PAGE)


@app.get("/frame.jpg")
async def frame() -> Response:
    import httpx
    try:
        r = httpx.get("http://127.0.0.1:8090/snapshot.jpg", timeout=3.0)
        if r.status_code == 200:
            return Response(content=r.content, media_type="image/jpeg")
    except httpx.RequestError:
        pass
    return Response(status_code=503, content=b"no frame")


@app.post("/solve")
async def solve(req: Request) -> JSONResponse:
    data = await req.json()
    clicks = data["clicks"]  # [{x,y}, x4]

    touches = json.loads((CALIB_DIR / "three_touches.json").read_text())
    intr = json.loads((CALIB_DIR / "d435i_intrinsics.json").read_text())
    K = np.array([[intr["fx"], 0, intr["cx"]],
                  [0, intr["fy"], intr["cy"]], [0, 0, 1]], dtype=np.float64)
    DIST = np.asarray(intr.get("coeffs", [0]*5), dtype=np.float64)

    obj_pts_base = np.array([
        touches["bl"]["tcp_mm_deg"][:3],
        touches["br"]["tcp_mm_deg"][:3],
        touches["tl"]["tcp_mm_deg"][:3],
        touches["table"]["tcp_mm_deg"][:3],
    ], dtype=np.float64) / 1000.0   # metres

    img_pts = np.array([[c["x"], c["y"]] for c in clicks], dtype=np.float64)

    ok, rvec, tvec = cv2.solvePnP(obj_pts_base, img_pts, K, DIST, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return JSONResponse({"error": "solvePnP failed"}, status_code=500)
    R, _ = cv2.Rodrigues(rvec)
    T_cam_base = np.eye(4); T_cam_base[:3, :3] = R; T_cam_base[:3, 3] = tvec.flatten()
    T_base_cam = np.linalg.inv(T_cam_base)
    cam_xyz = T_base_cam[:3, 3] * 1000.0

    proj, _ = cv2.projectPoints(obj_pts_base, rvec, tvec, K, DIST)
    errs = np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1).tolist()

    payload = {
        "T_base_cam": T_base_cam.tolist(),
        "method": "4-point PnP from user clicks (BL/BR/TL paper corners + TCP on table)",
        "inferred_camera_xyz_mm_base": cam_xyz.tolist(),
        "horizontal_distance_mm": float(np.linalg.norm(cam_xyz[:2])),
        "height_above_base_mm": float(cam_xyz[2]),
        "reprojection_errors_px": errs,
        "clicks": clicks,
    }
    (CALIB_DIR / "hand_eye.json").write_text(json.dumps(payload, indent=2))
    return JSONResponse({
        "camera_xyz_mm_base": [round(v, 1) for v in cam_xyz.tolist()],
        "horizontal_distance_mm": round(float(np.linalg.norm(cam_xyz[:2])), 1),
        "height_above_base_mm": round(cam_xyz[2], 1),
        "reprojection_errors_px": [round(e, 2) for e in errs],
        "saved": "calibration/hand_eye.json",
    })


if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8092, log_level="warning")
