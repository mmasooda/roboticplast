"""Chat UI — FastAPI + HTMX + WebSocket.

Runs on the Jetson host, port 8080 by default. Provides:
- `/` — chat page (HTMX)
- `/ws` — duplex WebSocket for chat turns
- `/camera/snapshot.jpg` — latest RGB frame (MJPEG-ish single-shot)
- `/estop` — one-click supervisor veto

The UI never talks to the robot directly. It posts turns to the orchestrator
HTTP surface.
"""

from __future__ import annotations

import asyncio
import logging
import os
from contextlib import asynccontextmanager

import httpx
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, PlainTextResponse, Response

logger = logging.getLogger(__name__)

ORCHESTRATOR_URL = os.environ.get("ORCHESTRATOR_URL", "http://127.0.0.1:9000")
LLM_URL = os.environ.get("LLM_URL", "http://127.0.0.1:8081")

INDEX_HTML = r"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <title>FR5 chat (Track A)</title>
  <style>
    body { font-family: system-ui, sans-serif; margin: 0; background: #0c0f14; color: #e7eaf0; }
    header { padding: 12px 16px; background: #141820; display: flex; justify-content: space-between; align-items: center; border-bottom: 1px solid #1d232c; }
    header h1 { font-size: 18px; margin: 0; font-weight: 600; }
    #estop { background: #b21f2d; color: #fff; border: 0; padding: 10px 18px; font-weight: 700; border-radius: 6px; cursor: pointer; }
    #estop:hover { background: #d82c3d; }
    main { display: grid; grid-template-columns: 1fr 1fr; gap: 1px; background: #1d232c; }
    #chat, #camera { background: #0c0f14; padding: 16px; min-height: calc(100vh - 54px); }
    #messages { height: calc(100vh - 190px); overflow-y: auto; font-family: ui-monospace, monospace; font-size: 13px; line-height: 1.45; }
    .turn { margin: 8px 0; padding: 8px 10px; border-radius: 4px; white-space: pre-wrap; }
    .turn.user { background: #1b2836; }
    .turn.bot  { background: #23293a; }
    .turn.err  { background: #3a1e25; color: #ffb7c0; }
    .turn.sys  { background: #162015; color: #a8d8a5; }
    .tool-call { color: #8ecae6; }
    input[type=text] { width: 100%; box-sizing: border-box; padding: 10px 12px; border-radius: 6px; border: 1px solid #2a313d; background: #141820; color: #e7eaf0; }
    #camera img { max-width: 100%; border-radius: 6px; }
    .badge { display: inline-block; padding: 2px 8px; border-radius: 10px; font-size: 11px; background: #23293a; }
  </style>
</head>
<body>
  <header>
    <h1>FR5 Chat <span class="badge">Track A</span></h1>
    <button id="estop" onclick="estop()">STOP</button>
  </header>
  <main>
    <section id="chat">
      <div id="messages"></div>
      <input id="input" type="text" placeholder='try: "move the water bottle 10 cm right at 3 cm/s"' autofocus>
    </section>
    <section id="camera">
      <img id="cam" src="/camera/snapshot.jpg?t=0" alt="camera feed">
      <div id="detections"></div>
    </section>
  </main>

<script>
const msgs = document.getElementById('messages');
const input = document.getElementById('input');

function add(role, text) {
  const d = document.createElement('div');
  d.className = 'turn ' + role;
  d.textContent = text;
  msgs.appendChild(d);
  msgs.scrollTop = msgs.scrollHeight;
}

const ws = new WebSocket((location.protocol==='https:'?'wss://':'ws://') + location.host + '/ws');
ws.onmessage = (ev) => {
  try {
    const m = JSON.parse(ev.data);
    if (m.role === 'tool-call') add('bot', '→ ' + m.text);
    else if (m.role === 'tool-result') add('bot', '← ' + m.text);
    else if (m.role === 'error') add('err', m.text);
    else if (m.role === 'system') add('sys', m.text);
    else add('bot', m.text);
  } catch (e) { add('bot', ev.data); }
};
ws.onopen  = () => add('sys', 'connected');
ws.onclose = () => add('err', 'disconnected');

input.addEventListener('keydown', (e) => {
  if (e.key === 'Enter' && input.value.trim()) {
    add('user', input.value);
    ws.send(input.value);
    input.value = '';
  }
});

function estop() {
  ws.send('STOP');
  add('user', 'STOP');
}

// Camera refresh
setInterval(() => {
  document.getElementById('cam').src = '/camera/snapshot.jpg?t=' + Date.now();
}, 500);
</script>
</body>
</html>"""


@asynccontextmanager
async def lifespan(app: FastAPI):  # noqa: ANN201
    app.state.http = httpx.AsyncClient(timeout=30.0)
    yield
    await app.state.http.aclose()


app = FastAPI(title="FR5 chat UI", lifespan=lifespan)


@app.get("/", response_class=HTMLResponse)
async def index() -> HTMLResponse:
    return HTMLResponse(INDEX_HTML)


@app.get("/health", response_class=PlainTextResponse)
async def health() -> PlainTextResponse:
    return PlainTextResponse("ok")


@app.websocket("/ws")
async def ws(ws_conn: WebSocket) -> None:
    await ws_conn.accept()
    try:
        while True:
            text = await ws_conn.receive_text()
            logger.info("ws recv: %s", text[:200])
            try:
                r = await app.state.http.post(
                    f"{ORCHESTRATOR_URL}/turn", json={"text": text}
                )
                if r.status_code != 200:
                    await ws_conn.send_json(
                        {"role": "error", "text": f"orchestrator HTTP {r.status_code}: {r.text[:300]}"}
                    )
                    continue
                data = r.json()
                if data.get("tool_call"):
                    await ws_conn.send_json(
                        {"role": "tool-call", "text": data["tool_call"]}
                    )
                if data.get("tool_result"):
                    await ws_conn.send_json(
                        {"role": "tool-result", "text": data["tool_result"]}
                    )
                if data.get("error"):
                    await ws_conn.send_json({"role": "error", "text": data["error"]})
            except httpx.RequestError as exc:
                await ws_conn.send_json(
                    {"role": "error", "text": f"orchestrator unreachable: {exc}"}
                )
            except Exception as exc:  # noqa: BLE001
                logger.exception("ws turn error")
                await ws_conn.send_json({"role": "error", "text": f"internal: {exc}"})
    except WebSocketDisconnect:
        logger.info("ws client disconnected")


@app.get("/camera/snapshot.jpg")
async def snapshot() -> Response:
    """Forward to orchestrator's latest-frame endpoint; 503 if unavailable."""
    try:
        r = await app.state.http.get(f"{ORCHESTRATOR_URL}/snapshot.jpg", timeout=2.0)
        if r.status_code == 200:
            return Response(content=r.content, media_type="image/jpeg")
    except httpx.RequestError:
        pass
    # 1x1 placeholder when no camera
    placeholder = bytes.fromhex(
        "ffd8ffe000104a46494600010100000100010000ffdb004300ffffffffffffffffff"
        "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff"
        "ffffffffffffffffffffffffffffffffffffffffffffffffffffc20011080001000103012200"
        "021101031101ffc4001f0000010501010101010100000000000000000102030405060708090a0b"
        "ffda0008010100003f00ffd9"
    )
    return Response(content=placeholder, media_type="image/jpeg", status_code=503)
