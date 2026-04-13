"""Hand-eye calibration: compute T_base_cam from detected card + FR5 pose.

Two modes:
  - Single-pose (quick, assumed T_tool_card = identity at TCP origin)
  - Multi-pose AX = YB (both T_tool_card and T_base_cam unknown; needs ≥3 poses)

Conventions:
  - Everything in SI (metres, radians) internally.
  - FR5 TCP pose is in (mm, deg) on the wire.
  - Camera intrinsics come from RealSense factory calibration or ROS camera_info.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from .card_detector import CARD_LONG_MM, CARD_SHORT_MM, CardDetection


@dataclass(slots=True)
class CameraIntrinsics:
    """Pinhole intrinsics. RealSense D435i at 640×480 factory values ≈ fx=fy=615, cx=320, cy=240."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int = 640
    height: int = 480
    dist_coeffs: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)

    @property
    def K(self) -> np.ndarray:
        return np.array(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )

    @property
    def dist_np(self) -> np.ndarray:
        return np.asarray(self.dist_coeffs, dtype=np.float64).reshape(-1, 1)


# D435i factory intrinsics at 640×480 (close enough without per-device recalibration).
D435I_DEFAULT = CameraIntrinsics(fx=615.0, fy=615.0, cx=320.0, cy=240.0)


def _card_object_points_m() -> np.ndarray:
    """Card corners in card frame (metres), ordered TL, TR, BR, BL. Z=0 (flat card)."""
    L = CARD_LONG_MM / 1000.0 / 2.0
    S = CARD_SHORT_MM / 1000.0 / 2.0
    return np.array(
        [
            [-L, -S, 0.0],  # TL
            [+L, -S, 0.0],  # TR
            [+L, +S, 0.0],  # BR
            [-L, +S, 0.0],  # BL
        ],
        dtype=np.float64,
    )


def solve_card_pose_cam(
    det: CardDetection, intrinsics: CameraIntrinsics = D435I_DEFAULT
) -> tuple[np.ndarray, np.ndarray] | None:
    """Run solvePnP on card corners → (R_cam_card, t_cam_card). t in metres."""
    obj = _card_object_points_m()
    img = det.corners_px.astype(np.float64)
    ok, rvec, tvec = cv2.solvePnP(
        obj, img, intrinsics.K, intrinsics.dist_np, flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    return R, tvec.flatten()


def quat_from_euler_deg(rx: float, ry: float, rz: float) -> np.ndarray:
    """FR5 TCP pose uses XYZ Euler (Roll-Pitch-Yaw in deg). Return 3x3 rotation matrix."""
    # The FR5 convention in GetActualTCPPose is ZYX order per Fairino docs.
    rx_r, ry_r, rz_r = math.radians(rx), math.radians(ry), math.radians(rz)
    cx, sx = math.cos(rx_r), math.sin(rx_r)
    cy, sy = math.cos(ry_r), math.sin(ry_r)
    cz, sz = math.cos(rz_r), math.sin(rz_r)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx  # ZYX intrinsic


def T_from_Rt(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    """4x4 SE(3) from 3x3 rotation + 3-vector translation."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t.flatten()
    return T


def T_base_tool_from_fr5(tcp_mm_deg: tuple[float, float, float, float, float, float]) -> np.ndarray:
    """Convert FR5 (x,y,z in mm, rx,ry,rz in deg) to 4x4 SE(3) in metres."""
    x, y, z, rx, ry, rz = tcp_mm_deg
    R = quat_from_euler_deg(rx, ry, rz)
    t = np.array([x, y, z]) / 1000.0
    return T_from_Rt(R, t)


def compute_T_base_cam(
    *,
    card_R_cam_card: np.ndarray,
    card_t_cam_card: np.ndarray,
    fr5_tcp_mm_deg: tuple[float, float, float, float, float, float],
    T_tool_card: np.ndarray | None = None,
) -> np.ndarray:
    """Single-pose solution.

    Math:
        T_base_card = T_base_tool @ T_tool_card
        T_cam_card  = T_cam_card (from PnP)
        T_base_cam  = T_base_card @ inv(T_cam_card)
    """
    T_base_tool = T_base_tool_from_fr5(fr5_tcp_mm_deg)
    if T_tool_card is None:
        T_tool_card = np.eye(4)  # card center at TCP origin, card plane ⟂ tool Z
    T_base_card = T_base_tool @ T_tool_card
    T_cam_card = T_from_Rt(card_R_cam_card, card_t_cam_card)
    T_base_cam = T_base_card @ np.linalg.inv(T_cam_card)
    return T_base_cam


def project_base_origin(
    T_base_cam: np.ndarray, intrinsics: CameraIntrinsics
) -> tuple[int, int] | None:
    """Project base_link origin (0,0,0) onto camera pixels — sanity-check overlay."""
    T_cam_base = np.linalg.inv(T_base_cam)
    p_cam = T_cam_base @ np.array([0.0, 0.0, 0.0, 1.0])
    if p_cam[2] <= 0:
        return None
    u = intrinsics.fx * p_cam[0] / p_cam[2] + intrinsics.cx
    v = intrinsics.fy * p_cam[1] / p_cam[2] + intrinsics.cy
    return int(u), int(v)


def project_point_base(
    T_base_cam: np.ndarray, intrinsics: CameraIntrinsics, xyz_base_m: np.ndarray
) -> tuple[int, int] | None:
    """Project an arbitrary base-frame point onto camera pixels."""
    T_cam_base = np.linalg.inv(T_base_cam)
    p_cam = T_cam_base @ np.r_[xyz_base_m, 1.0]
    if p_cam[2] <= 0:
        return None
    u = intrinsics.fx * p_cam[0] / p_cam[2] + intrinsics.cx
    v = intrinsics.fy * p_cam[1] / p_cam[2] + intrinsics.cy
    return int(u), int(v)


def fr5_v6_keypoints_base(tcp_mm_deg: tuple[float, float, float, float, float, float]) -> dict[str, np.ndarray]:
    """Known points in base frame: base origin + TCP (from FR5 directly).

    (Full arm FK would add shoulder/elbow/wrist — we only use base + TCP here
    since those are the ones visually identifiable without per-joint detection.)
    """
    x, y, z, *_ = tcp_mm_deg
    return {
        "base_origin": np.array([0.0, 0.0, 0.0]),
        "tcp": np.array([x / 1000.0, y / 1000.0, z / 1000.0]),
    }
