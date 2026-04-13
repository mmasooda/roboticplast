"""HTTP facade over the orchestrator core — used by the chat UI.

Wires real LLM (llama.cpp-server) to dev-stub motion and perception.
Set `FR5_USE_MOCK=1` to spin up a mock FR5 XML-RPC server inline and use the
real `FR5Client` against it.
"""

from __future__ import annotations

import asyncio
import logging
import os
import threading
from contextlib import asynccontextmanager
from typing import Any

from fastapi import FastAPI, Request, Response
from fastapi.responses import JSONResponse

from services.fairino_client import FR5Client

from .live_perception import LivePerception
from .llm_client import LLMClient
from .orchestrator import (
    MotionBackend,
    Orchestrator,
    OrchestratorConfig,
    PerceptionBackend,
    SupervisorGate,
)

logger = logging.getLogger(__name__)


# --------------------------------------------------------------- dev stubs
class _AlwaysOKSupervisor(SupervisorGate):
    def motion_enabled(self) -> bool:
        return True

    def reason(self) -> str:
        return ""


class _LoggingMotion(MotionBackend):
    """Records calls; can also forward to a real FR5Client."""

    def __init__(
        self,
        client: FR5Client | None = None,
        perception: LivePerception | None = None,
    ) -> None:
        self.log: list[dict[str, Any]] = []
        self._client = client
        self._perception = perception
        if client is not None:
            client.enable_motion_commands()

    def move_object(
        self, object_name: str, dx_m: float, dy_m: float, dz_m: float, speed_m_s: float
    ) -> dict[str, Any]:
        """Hover 10 cm above the perceived object, plus the (dx, dy, dz) offset.

        Vision-driven: we LOCATE the object, compute hover-target = object pose
        + (dx, dy, dz + 0.10 m safety hover), preserve current tool orientation,
        and send MoveJ (with IK) to get there. If perception fails, fall back
        to the old relative-delta behaviour so that the chat-only demo still works.
        """
        record: dict[str, Any] = {
            "action": "move_object",
            "object": object_name,
            "dx_m": dx_m, "dy_m": dy_m, "dz_m": dz_m,
            "speed_m_s": speed_m_s,
        }
        if self._client is None:
            record["dispatched"] = False
            record["note"] = "no robot backend configured"
            self.log.append(record)
            return record

        # Find the object in base frame via camera + calibration.
        obj_xyz_m: tuple[float, float, float] | None = None
        if self._perception is not None:
            try:
                hits = self._perception.locate_object(object_name)
                if hits:
                    x, y, z = hits[0]["pose_base_link"]
                    obj_xyz_m = (float(x), float(y), float(z))
                    record["perception_pose_mm"] = [round(v * 1000, 1) for v in obj_xyz_m]
                    record["perception_pixel"] = hits[0].get("pixel")
                    record["perception_depth_mm"] = hits[0].get("depth_mm")
                    record["perception_confidence"] = round(float(hits[0]["confidence"]), 2)
                else:
                    record["perception_pose_mm"] = None
                    record["note_perception"] = f"'{object_name}' not detected; using relative motion fallback"
            except Exception as exc:  # noqa: BLE001
                record["note_perception"] = f"perception failed: {exc}"

        try:
            reply = self._client.call("GetActualTCPPose", 0)
            if int(reply[0]) != 0 or len(reply) < 7:
                record["dispatched"] = False
                record["error"] = f"GetActualTCPPose error: {reply}"
                self.log.append(record)
                return record
            cur_x, cur_y, cur_z, rx, ry, rz = [float(v) for v in reply[1:7]]

            if obj_xyz_m is not None:
                # Hover target: object pose + (dx, dy, dz + 0.10 m hover)
                hover = 0.10  # 10 cm safety hover above the object
                target_x = obj_xyz_m[0] * 1000.0 + dx_m * 1000.0
                target_y = obj_xyz_m[1] * 1000.0 + dy_m * 1000.0
                target_z = obj_xyz_m[2] * 1000.0 + dz_m * 1000.0 + hover * 1000.0
                record["target_source"] = "perception+hover"
            else:
                # Fallback: relative motion from current TCP
                target_x = cur_x + dx_m * 1000.0
                target_y = cur_y + dy_m * 1000.0
                target_z = cur_z + dz_m * 1000.0
                record["target_source"] = "relative-to-current-TCP"

            target_mm = (target_x, target_y, target_z, rx, ry, rz)
            speed_pct = max(1.0, min(20.0, speed_m_s * 100.0))
            rc = self._client.move_j_to_tcp(
                target_tcp_mm_deg=target_mm,
                speed_pct=speed_pct,
                ovl_pct=100.0,
                allow_motion=True,
            )
            record["dispatched"] = True
            record["rc"] = int(rc)
            record["from_tcp_mm"] = [round(v, 2) for v in (cur_x, cur_y, cur_z, rx, ry, rz)]
            record["to_tcp_mm"] = [round(v, 2) for v in target_mm]
            record["speed_pct"] = round(speed_pct, 2)
        except Exception as exc:  # noqa: BLE001
            record["dispatched"] = False
            record["error"] = str(exc)
        self.log.append(record)
        return record

    def abort(self) -> dict[str, Any]:
        rec = {"action": "abort"}
        if self._client is not None:
            try:
                rec["rc"] = int(self._client.stop_motion())
            except Exception as exc:  # noqa: BLE001
                rec["error"] = str(exc)
        self.log.append(rec)
        return rec

    def set_spray(self, on: bool) -> dict[str, Any]:
        return {"spray": on, "dispatched": False, "note": "Track B only"}

    def set_lift_height(self, height_m: float) -> dict[str, Any]:
        return {"height_m": height_m, "dispatched": False, "note": "Track B only"}


class _StaticPerception(PerceptionBackend):
    def locate_object(self, name: str) -> list[dict[str, Any]]:
        lname = name.lower()
        if "bottle" in lname:
            return [
                {
                    "label": "water bottle",
                    "confidence": 0.87,
                    "pose_base_link": [0.45, 0.08, 0.12],
                }
            ]
        if "card" in lname:
            return [
                {
                    "label": "credit card",
                    "confidence": 0.78,
                    "pose_base_link": [0.38, -0.05, 0.08],
                }
            ]
        if "cup" in lname:
            return [
                {
                    "label": "coffee cup",
                    "confidence": 0.82,
                    "pose_base_link": [0.42, 0.18, 0.11],
                }
            ]
        return []

    def describe_scene(self) -> str:
        return "Static dev scene: water bottle at (0.45, 0.08), credit card at (0.38, -0.05), coffee cup at (0.42, 0.18) in base_link metres."


# --------------------------------------------------------------- FastAPI wiring
@asynccontextmanager
async def lifespan(app: FastAPI):  # noqa: ANN201
    llm = LLMClient(
        base_url=os.environ.get("LLM_URL", "http://127.0.0.1:8081"),
        system_prompt=_load_system_prompt(),
    )

    # If FR5_USE_MOCK=1, start an in-process mock server on port 24003 and point
    # FR5Client at it. Otherwise connect to the real robot at FR5_IP.
    fr5_client: FR5Client | None = None
    mock_srv = None
    if os.environ.get("FR5_USE_MOCK", "1") == "1":
        from tests.integration.mock_fr5_server import run as _run_mock

        mock_srv, _thread, _state = _run_mock(host="127.0.0.1", port=24003)
        fr5_client = FR5Client(ip="127.0.0.1", port=24003)
        fr5_client.connect()
        logger.info("orchestrator: using in-process mock FR5 at :24003")
    else:
        ip = os.environ.get("FR5_IP", "192.168.58.2")
        try:
            fr5_client = FR5Client(ip=ip)
            fr5_client.connect()
            status = fr5_client.ensure_ready()
            logger.info("orchestrator: connected to real FR5 at %s; ready status: %s", ip, status)
        except Exception as exc:  # noqa: BLE001
            logger.warning("orchestrator: real FR5 at %s unreachable (%s); motion will no-op", ip, exc)
            fr5_client = None

    use_live = os.environ.get("LIVE_PERCEPTION", "1") == "1"
    live_perception: LivePerception | None = None
    if use_live:
        try:
            live_perception = LivePerception(
                camera_url=os.environ.get("CAMERA_URL", "http://127.0.0.1:8090"),
            )
            logger.info("orchestrator: using LivePerception (RGB-D + calibration)")
        except Exception as exc:  # noqa: BLE001
            logger.warning("LivePerception init failed (%s); falling back to static scene", exc)

    motion = _LoggingMotion(client=fr5_client, perception=live_perception)
    perception = live_perception if live_perception is not None else _StaticPerception()
    supervisor = _AlwaysOKSupervisor()
    orch = Orchestrator(
        llm=llm,
        motion=motion,
        perception=perception,
        supervisor=supervisor,
        config=OrchestratorConfig(track=os.environ.get("TRACK", "A")),
    )
    app.state.orch = orch
    app.state.motion = motion
    try:
        yield
    finally:
        llm.close()
        if mock_srv is not None:
            mock_srv.shutdown()


def _load_system_prompt() -> str:
    candidates = [
        os.environ.get("SYSTEM_PROMPT_PATH") or "",
        "/home/orin/work/fr5-vlm-cobot/services/llm/system_prompt.md",
        "/app/services/llm/system_prompt.md",
    ]
    for path in candidates:
        if path and os.path.isfile(path):
            with open(path, encoding="utf-8") as fh:
                return fh.read()
    # Minimal default so the demo still works if the file is missing.
    return (
        "You are a strict JSON generator. Output ONLY a single-line JSON tool call of the form "
        '{"tool": "<name>", "arguments": {...}}. '
        "Available tools: locate_object(name), describe_scene(), move_object(object_name, dx_m, dy_m, dz_m, speed_m_s), "
        "set_spray(on), set_lift_height(height_m), abort(), ask_operator(question). "
        "Clamp move_object: |dx|,|dy|,|dz| <= 0.30 m, speed_m_s in (0, 0.05] for Track A. "
        "Emit exactly one JSON object per turn. Do NOT include reasoning, backticks, or prose."
    )


app = FastAPI(title="FR5 orchestrator HTTP facade", lifespan=lifespan)


@app.get("/health")
async def health() -> dict[str, str]:
    return {"status": "ok"}


@app.post("/turn")
async def turn(req: Request) -> JSONResponse:
    body = await req.json()
    text = str(body.get("text", ""))
    orch: Orchestrator = req.app.state.orch
    result = await asyncio.get_running_loop().run_in_executor(None, orch.handle, text)
    payload: dict[str, Any] = {}
    if result.tool_call is not None:
        payload["tool_call"] = f"{result.tool_call.name}({result.tool_call.arguments})"
    if result.tool_result is not None:
        payload["tool_result"] = str(result.tool_result)
    if result.error:
        payload["error"] = result.error
    if result.refused:
        payload["refused"] = True
    return JSONResponse(payload)


@app.post("/estop")
async def estop(req: Request) -> dict[str, str]:
    motion: _LoggingMotion = req.app.state.motion
    motion.abort()
    return {"status": "aborted"}


@app.get("/snapshot.jpg")
async def snapshot() -> Response:
    """Pass-through to the camera service. 503 if camera not running."""
    import httpx

    cam_url = os.environ.get("CAMERA_URL", "http://127.0.0.1:8090")
    try:
        async with httpx.AsyncClient(timeout=2.0) as c:
            r = await c.get(f"{cam_url}/snapshot.jpg")
            if r.status_code == 200:
                return Response(content=r.content, media_type="image/jpeg")
    except httpx.RequestError:
        pass
    return Response(status_code=503, content=b"camera unavailable")
