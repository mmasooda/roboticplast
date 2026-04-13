"""Pixel → base_link pose via depth + hand-eye extrinsic.

Usage::

    pe = PoseEstimator(intrinsics, T_base_cam)
    pose = pe.pixel_to_base(cx, cy, depth_m)  # returns (x,y,z) in base_link

The hand-eye extrinsic `T_base_cam` is a 4x4 transform from base_link to the
color optical frame. It is produced by the hand-eye calibration procedure and
loaded from `calibration/hand_eye.yaml`.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(slots=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int


class PoseEstimator:
    def __init__(self, intrinsics: CameraIntrinsics, T_base_cam: np.ndarray) -> None:
        if T_base_cam.shape != (4, 4):
            raise ValueError("T_base_cam must be 4x4")
        self.intrinsics = intrinsics
        self.T_base_cam = np.asarray(T_base_cam, dtype=np.float64)

    def pixel_to_camera_frame(self, u: float, v: float, depth_m: float) -> np.ndarray:
        """Back-project (u, v, depth) into 3D point in camera optical frame (metres)."""
        K = self.intrinsics
        z = depth_m
        x = (u - K.cx) * z / K.fx
        y = (v - K.cy) * z / K.fy
        return np.array([x, y, z], dtype=np.float64)

    def pixel_to_base(self, u: float, v: float, depth_m: float) -> np.ndarray:
        """(u, v, depth) → (x, y, z) in base_link frame."""
        p_cam = self.pixel_to_camera_frame(u, v, depth_m)
        p_cam_h = np.r_[p_cam, 1.0]
        p_base = self.T_base_cam @ p_cam_h
        return p_base[:3]

    @staticmethod
    def median_depth_around(depth_image: np.ndarray, u: int, v: int, half: int = 3) -> float | None:
        """Median depth (metres) in a (2*half+1)^2 window around (u,v).

        Assumes `depth_image` is in metres (float32) or uint16 with 1 mm units.
        Returns None if no valid depth in window.
        """
        h, w = depth_image.shape[:2]
        u0, u1 = max(0, u - half), min(w, u + half + 1)
        v0, v1 = max(0, v - half), min(h, v + half + 1)
        patch = depth_image[v0:v1, u0:u1]
        if patch.dtype == np.uint16:
            patch_m = patch.astype(np.float32) / 1000.0
        else:
            patch_m = patch.astype(np.float32)
        valid = patch_m[patch_m > 0]
        if valid.size == 0:
            return None
        return float(np.median(valid))
