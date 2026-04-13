"""Camera service — RGB + aligned depth from the D435i, via pyrealsense2.

Endpoints:
  GET /snapshot.jpg          — latest color frame, JPEG
  GET /depth.raw             — latest aligned depth, raw uint16 little-endian
                               (width*height*2 bytes, in millimetres)
  GET /depth_at?u=U&v=V      — depth in millimetres at pixel (u, v),
                               median of 5x5 patch, 0 if no valid reading
  GET /intrinsics            — {fx, fy, cx, cy, width, height}
  GET /health

The service keeps one RealSense pipeline alive in a background thread, aligns
depth to color, and publishes both frames atomically.
"""

from __future__ import annotations

import logging
import struct
import threading
import time
from contextlib import asynccontextmanager

import cv2
import numpy as np
from fastapi import FastAPI, Response
from fastapi.responses import JSONResponse

try:
    import pyrealsense2 as rs  # type: ignore
    HAS_RS = True
except ImportError:
    HAS_RS = False

logger = logging.getLogger(__name__)


class _CameraWorker:
    """Background thread: RealSense pipeline, keeps latest (rgb_jpeg, depth_u16) pair."""

    def __init__(self) -> None:
        self._latest_jpeg: bytes | None = None
        self._latest_depth: np.ndarray | None = None  # uint16, HxW, millimetres
        self._intrinsics: dict[str, float] | None = None
        self._latest_ts: float = 0.0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="camera-rgbd", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    @property
    def snapshot(self) -> bytes | None:
        with self._lock:
            return self._latest_jpeg

    @property
    def depth_mm(self) -> np.ndarray | None:
        with self._lock:
            return None if self._latest_depth is None else self._latest_depth.copy()

    @property
    def intrinsics(self) -> dict[str, float] | None:
        return self._intrinsics

    @property
    def age_s(self) -> float:
        return float("inf") if self._latest_ts == 0 else time.monotonic() - self._latest_ts

    def depth_at(self, u: int, v: int, half: int = 3) -> float:
        """Median depth in (2*half+1)^2 window around (u,v) in mm. 0 if no valid sample."""
        with self._lock:
            if self._latest_depth is None:
                return 0.0
            d = self._latest_depth
        h, w = d.shape
        if not (0 <= u < w and 0 <= v < h):
            return 0.0
        u0, u1 = max(0, u - half), min(w, u + half + 1)
        v0, v1 = max(0, v - half), min(h, v + half + 1)
        patch = d[v0:v1, u0:u1]
        valid = patch[patch > 0]
        return float(np.median(valid)) if valid.size else 0.0

    # ----------------------------------------------------------- pipeline thread
    def _run(self) -> None:
        if not HAS_RS:
            logger.error("pyrealsense2 not available; camera service cannot start")
            return
        pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        profile = pipe.start(cfg)
        align = rs.align(rs.stream.color)
        try:
            cs = profile.get_device().first_color_sensor()
            if cs.supports(rs.option.enable_auto_exposure):
                cs.set_option(rs.option.enable_auto_exposure, 1)
            intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
            self._intrinsics = {
                "fx": intr.fx, "fy": intr.fy, "cx": intr.ppx, "cy": intr.ppy,
                "width": intr.width, "height": intr.height,
            }
            logger.info("RealSense pipeline running: %s", self._intrinsics)
            while not self._stop.is_set():
                try:
                    frames = pipe.wait_for_frames(1000)
                except RuntimeError as exc:
                    logger.warning("frame wait timeout: %s", exc)
                    continue
                frames = align.process(frames)
                color = frames.get_color_frame()
                depth = frames.get_depth_frame()
                if not color or not depth:
                    continue
                bgr = np.asanyarray(color.get_data())
                depth_mm = np.asanyarray(depth.get_data())  # uint16 mm
                ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not ok:
                    continue
                with self._lock:
                    self._latest_jpeg = bytes(buf)
                    self._latest_depth = depth_mm.copy()
                    self._latest_ts = time.monotonic()
        finally:
            try:
                pipe.stop()
            except Exception:  # noqa: BLE001
                pass


@asynccontextmanager
async def lifespan(app: FastAPI):  # noqa: ANN201
    w = _CameraWorker()
    w.start()
    app.state.camera = w
    # Don't block the event-loop startup on first frame; the thread will catch up.
    # Endpoints return 503 until ready.
    try:
        yield
    finally:
        w.stop()


app = FastAPI(title="FR5 camera service (RGB-D)", lifespan=lifespan)


@app.get("/health")
async def health() -> JSONResponse:
    w: _CameraWorker = app.state.camera
    intr = w.intrinsics or {}
    return JSONResponse({
        "status": "ok" if w.snapshot is not None else "starting",
        "last_frame_s_ago": round(w.age_s, 3),
        "frame_bytes": len(w.snapshot) if w.snapshot else 0,
        "has_depth": w.depth_mm is not None,
        "intrinsics": intr,
    })


@app.get("/snapshot.jpg")
async def snapshot() -> Response:
    w: _CameraWorker = app.state.camera
    jpg = w.snapshot
    if jpg is None:
        return Response(status_code=503, content=b"no frame yet")
    return Response(content=jpg, media_type="image/jpeg")


@app.get("/depth.raw")
async def depth_raw() -> Response:
    """Raw uint16 depth buffer (row-major, little-endian, mm)."""
    w: _CameraWorker = app.state.camera
    d = w.depth_mm
    if d is None:
        return Response(status_code=503, content=b"no depth")
    return Response(content=d.tobytes(), media_type="application/octet-stream",
                    headers={"X-Width": str(d.shape[1]), "X-Height": str(d.shape[0])})


@app.get("/depth_at")
async def depth_at(u: int, v: int, half: int = 3) -> JSONResponse:
    """Depth (mm) at pixel (u,v). Returns 0 if no valid depth."""
    w: _CameraWorker = app.state.camera
    z_mm = w.depth_at(int(u), int(v), int(half))
    return JSONResponse({"u": int(u), "v": int(v), "depth_mm": z_mm, "valid": z_mm > 0})


@app.get("/intrinsics")
async def intrinsics() -> JSONResponse:
    w: _CameraWorker = app.state.camera
    return JSONResponse(w.intrinsics or {})
