"""Live perception — fetch RGB + depth from camera service, project to base frame.

Responsibilities:
  - Pull the latest RGB frame and aligned depth (mm) from the camera service.
  - For `locate_object(name)`: detect the requested object in the RGB frame
    (simple color-based detector for common lab objects; Gemma-4 vision planned
    for open-vocab), then sample depth at its center, back-project through the
    factory intrinsics, and transform with T_base_cam into base_link frame.
  - For `describe_scene()`: optional Gemma-4 multimodal description.

Pixel → base_link pipeline:
  1. Get depth at pixel (u, v) from /depth_at (median of 5×5 patch in mm).
  2. Back-project: X_cam = (u - cx) * Z / fx,  Y_cam = (v - cy) * Z / fy,  Z_cam = Z.
  3. Apply T_base_cam from hand_eye.json → pose in base_link (metres).
"""

from __future__ import annotations

import json
import logging
import pathlib
from typing import Any

import cv2
import httpx
import numpy as np

logger = logging.getLogger(__name__)

CALIB_PATH = pathlib.Path("/home/orin/work/fr5-vlm-cobot/calibration/hand_eye.json")


# Coarse HSV windows for a few dev objects. These are intentionally simple —
# they're good enough to demonstrate the pipeline with a well-placed single
# object in frame. Proper detection (YOLO / OWL-ViT / Gemma) replaces this.
HSV_WINDOWS: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int]]]] = {
    "water bottle": [
        ((90, 80, 60), (130, 255, 255)),   # blue-capped water bottle
        ((35, 40, 40), (90, 255, 255)),    # green label / soft green bottle
    ],
    "bottle":        [((90, 80, 60), (130, 255, 255)), ((35, 40, 40), (90, 255, 255))],
    "credit card":   [((0, 0, 30),   (179, 90, 220))],  # mostly grey/dark
    "card":          [((0, 0, 30),   (179, 90, 220))],
    "coffee cup":    [((0, 100, 40), (10, 255, 200)), ((170, 100, 40), (179, 255, 200))],  # red
    "cup":           [((0, 100, 40), (10, 255, 200)), ((170, 100, 40), (179, 255, 200))],
}


class LivePerception:
    """Perception backend that drives off real RGB-D frames + calibration."""

    def __init__(
        self,
        camera_url: str = "http://127.0.0.1:8090",
        calib_path: pathlib.Path = CALIB_PATH,
    ) -> None:
        self.camera_url = camera_url.rstrip("/")
        self._http = httpx.Client(timeout=4.0)
        self._calib_path = calib_path
        self._T_base_cam: np.ndarray | None = None
        self._intrinsics: dict[str, float] | None = None
        self._reload_calibration()

    def _reload_calibration(self) -> None:
        if not self._calib_path.exists():
            logger.warning("no calibration file at %s; perception will fail for locate_object", self._calib_path)
            self._T_base_cam = None
            return
        d = json.loads(self._calib_path.read_text())
        self._T_base_cam = np.asarray(d["T_base_cam"], dtype=np.float64)
        if "intrinsics" in d:
            self._intrinsics = dict(d["intrinsics"])

    # ---------------------------------------------------------- camera
    def _fetch_rgb(self) -> np.ndarray | None:
        try:
            r = self._http.get(f"{self.camera_url}/snapshot.jpg")
            if r.status_code != 200:
                return None
            arr = np.frombuffer(r.content, dtype=np.uint8)
            return cv2.imdecode(arr, cv2.IMREAD_COLOR)
        except httpx.RequestError:
            return None

    def _fetch_intrinsics(self) -> dict[str, float] | None:
        if self._intrinsics is not None:
            return self._intrinsics
        try:
            r = self._http.get(f"{self.camera_url}/intrinsics")
            if r.status_code != 200:
                return None
            self._intrinsics = r.json()
            return self._intrinsics
        except httpx.RequestError:
            return None

    def _depth_at(self, u: int, v: int, half: int = 3) -> float:
        try:
            r = self._http.get(
                f"{self.camera_url}/depth_at",
                params={"u": u, "v": v, "half": half},
            )
            if r.status_code != 200:
                return 0.0
            return float(r.json().get("depth_mm", 0.0))
        except httpx.RequestError:
            return 0.0

    # ---------------------------------------------------------- detection
    def _detect_by_color(self, bgr: np.ndarray, name: str) -> tuple[int, int, int, int] | None:
        """Return (u, v, area_px, max_hsv_match_area) or None."""
        windows = HSV_WINDOWS.get(name.lower())
        if not windows:
            return None
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        total_mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lo, hi in windows:
            m = cv2.inRange(hsv, np.array(lo), np.array(hi))
            total_mask |= m
        total_mask = cv2.morphologyEx(total_mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        total_mask = cv2.morphologyEx(total_mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        contours, _ = cv2.findContours(total_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_area = 0
        for c in contours:
            area = int(cv2.contourArea(c))
            if area < 200:
                continue
            if area > best_area:
                best_area = area
                M = cv2.moments(c)
                if M["m00"] > 0:
                    u = int(M["m10"] / M["m00"])
                    v = int(M["m01"] / M["m00"])
                    x, y, w, h = cv2.boundingRect(c)
                    best = (u, v, area, max(w, h))
        return best

    # ---------------------------------------------------------- projection
    def _pixel_to_base(self, u: int, v: int, z_mm: float) -> np.ndarray | None:
        if self._T_base_cam is None:
            return None
        intr = self._fetch_intrinsics()
        if intr is None:
            return None
        z_m = z_mm / 1000.0
        X = (u - intr["cx"]) * z_m / intr["fx"]
        Y = (v - intr["cy"]) * z_m / intr["fy"]
        Z = z_m
        p_cam = np.array([X, Y, Z, 1.0])
        p_base = self._T_base_cam @ p_cam
        return p_base[:3]

    # ---------------------------------------------------------- perception API
    def locate_object(self, name: str) -> list[dict[str, Any]]:
        bgr = self._fetch_rgb()
        if bgr is None:
            logger.warning("locate_object: no RGB frame")
            return []
        hit = self._detect_by_color(bgr, name)
        if hit is None:
            logger.info("locate_object(%s): no color match", name)
            return []
        u, v, area_px, bbox_max = hit
        z_mm = self._depth_at(u, v, half=4)
        if z_mm <= 0:
            logger.info("locate_object(%s): detected at (%d, %d) but depth invalid", name, u, v)
            return []
        pose_base = self._pixel_to_base(u, v, z_mm)
        if pose_base is None:
            logger.warning("locate_object(%s): no calibration; cannot project", name)
            return []
        confidence = min(1.0, area_px / 6000.0)
        logger.info(
            "locate_object(%s) pixel=(%d,%d) depth=%.0fmm pose_base=[%.3f,%.3f,%.3f] conf=%.2f",
            name, u, v, z_mm, *pose_base.tolist(), confidence,
        )
        return [{
            "label": name,
            "confidence": float(confidence),
            "pose_base_link": [float(x) for x in pose_base.tolist()],
            "pixel": [u, v],
            "depth_mm": z_mm,
            "bbox_max_px": int(bbox_max),
        }]

    def describe_scene(self) -> str:
        bgr = self._fetch_rgb()
        if bgr is None:
            return "camera unavailable"
        h, w = bgr.shape[:2]
        mean_hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).mean(axis=(0, 1))
        # Quick summary of what colors are present; richer scene description is a
        # follow-up with Gemma-4 multimodal.
        candidates = []
        for name in ("water bottle", "credit card", "coffee cup"):
            hit = self._detect_by_color(bgr, name)
            if hit is not None:
                u, v, area, _ = hit
                z_mm = self._depth_at(u, v)
                candidates.append(f"{name} at pixel ({u},{v}) depth {z_mm:.0f}mm area {area}px")
        if not candidates:
            return f"No known objects detected in {w}x{h} frame (mean HSV {mean_hsv})"
        return "Detected: " + "; ".join(candidates)

    def close(self) -> None:
        self._http.close()
