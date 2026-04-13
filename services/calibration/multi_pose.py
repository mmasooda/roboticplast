"""Multi-pose hand-eye calibration (AX = YB) with unknown tool-to-card offset.

Inputs: N ≥ 3 observations, each containing
  - T_base_tool_i  (from FR5 GetActualTCPPose)
  - T_cam_card_i   (from solvePnP on the detected card)

Outputs:
  - T_base_cam     (what the robot "sees" the world through the camera)
  - T_tool_card    (where the card is mounted on the end-effector)

Uses OpenCV 4.x `calibrateRobotWorldHandEye` which implements Shah's method.
"""

from __future__ import annotations

import json
import pathlib
from dataclasses import dataclass, field
from typing import Any

import cv2
import numpy as np


@dataclass(slots=True)
class CalibObservation:
    """One synchronized (robot pose, card-in-camera) observation."""

    tcp_mm_deg: tuple[float, float, float, float, float, float]
    card_R_cam_card: list[list[float]]   # 3x3 rotation
    card_t_cam_card: list[float]         # 3-vector, metres
    note: str = ""


@dataclass
class CalibResult:
    T_base_cam: np.ndarray  # 4x4
    T_tool_card: np.ndarray  # 4x4
    n_poses: int
    residuals_mm: list[float] = field(default_factory=list)

    def as_dict(self) -> dict[str, Any]:
        return {
            "T_base_cam": self.T_base_cam.tolist(),
            "T_tool_card": self.T_tool_card.tolist(),
            "n_poses": self.n_poses,
            "residuals_mm": self.residuals_mm,
        }


def _T_from_Rt(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).flatten()
    return T


def _euler_zyx_deg_to_R(rx: float, ry: float, rz: float) -> np.ndarray:
    import math

    rx, ry, rz = map(math.radians, (rx, ry, rz))
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _T_base_tool(tcp: tuple[float, float, float, float, float, float]) -> np.ndarray:
    x, y, z, rx, ry, rz = tcp
    R = _euler_zyx_deg_to_R(rx, ry, rz)
    t = np.array([x, y, z]) / 1000.0
    return _T_from_Rt(R, t)


def solve_ax_yb(observations: list[CalibObservation]) -> CalibResult:
    """Classic eye-to-hand with unknown object offset.

    Assembles R_base2gripper, t_base2gripper (from FR5) and R_world2cam, t_world2cam
    (from PnP on the card), then calls `cv2.calibrateRobotWorldHandEye`.

    Interpretation:
      X = T_gripper_card   (≡ T_tool_card, what we want to learn)
      Y = T_base_cam       (≡ what we want to learn)
      Z = T_world_cam = T_cam_card (PnP gives us this directly)

    NOTE OpenCV calls its parameters:
      R_world2cam, t_world2cam  ← from PnP (object = card, camera static)
      R_base2gripper, t_base2gripper ← from FR5 forward kinematics
      Returns: (R_base2world, t_base2world), (R_gripper2cam, t_gripper2cam)
    """
    if len(observations) < 3:
        raise ValueError("need at least 3 observations")

    R_w2c: list[np.ndarray] = []
    t_w2c: list[np.ndarray] = []
    R_b2g: list[np.ndarray] = []
    t_b2g: list[np.ndarray] = []
    for obs in observations:
        # T_cam_card: card in camera frame (from PnP)
        R_w2c.append(np.asarray(obs.card_R_cam_card, dtype=np.float64))
        t_w2c.append(np.asarray(obs.card_t_cam_card, dtype=np.float64).reshape(3, 1))
        # T_base_tool from FR5, then we want T_base2gripper which equals T_base_tool
        T_bt = _T_base_tool(obs.tcp_mm_deg)
        R_b2g.append(T_bt[:3, :3])
        t_b2g.append(T_bt[:3, 3].reshape(3, 1))

    R_b2w, t_b2w, R_g2c, t_g2c = cv2.calibrateRobotWorldHandEye(
        R_world2cam=R_w2c, t_world2cam=t_w2c,
        R_base2gripper=R_b2g, t_base2gripper=t_b2g,
        method=cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH,
    )

    T_base_world = _T_from_Rt(R_b2w, t_b2w)          # base → card_world frame
    T_gripper_cam = _T_from_Rt(R_g2c, t_g2c)          # gripper → cam
    T_base_cam = T_base_world @ np.linalg.inv(_T_from_Rt(R_w2c[0], t_w2c[0])) @ T_gripper_cam @ np.linalg.inv(R_b2g[0] @ np.eye(3))
    # Simpler and more reliable: use the identity
    #   T_base_cam = T_base_gripper_i @ T_gripper_cam  (camera is static wrt base → should be consistent across i)
    # Average over i for robustness:
    T_base_cams = []
    T_tool_cards = []
    for Rg, tg, Rwc, twc in zip(R_b2g, t_b2g, R_w2c, t_w2c):
        T_base_gripper = _T_from_Rt(Rg, tg)
        T_cam_world = np.linalg.inv(_T_from_Rt(Rwc, twc))
        # base → cam: base -> gripper (FR5) -> cam (Y = gripper2cam fixed)
        T_bc = T_base_gripper @ T_gripper_cam
        T_base_cams.append(T_bc)
        # tool → card: card in tool frame (= inverse of gripper2cam @ cam→card
        # but simpler: since X = gripper_card, use T_gripper_cam @ T_cam_card = T_gripper_card
        T_cam_card = _T_from_Rt(Rwc, twc)
        T_tc = T_gripper_cam @ T_cam_card
        T_tool_cards.append(T_tc)

    T_base_cam_avg = _average_SE3(T_base_cams)
    T_tool_card_avg = _average_SE3(T_tool_cards)

    # Residuals: for each pose, project card corners back and compare.
    residuals_mm: list[float] = []
    for obs in observations:
        T_bt = _T_base_tool(obs.tcp_mm_deg)
        T_base_card_from_robot = T_bt @ T_tool_card_avg
        T_base_card_from_vision = T_base_cam_avg @ _T_from_Rt(
            np.asarray(obs.card_R_cam_card), np.asarray(obs.card_t_cam_card)
        )
        err = T_base_card_from_vision[:3, 3] - T_base_card_from_robot[:3, 3]
        residuals_mm.append(float(np.linalg.norm(err) * 1000.0))

    return CalibResult(
        T_base_cam=T_base_cam_avg,
        T_tool_card=T_tool_card_avg,
        n_poses=len(observations),
        residuals_mm=residuals_mm,
    )


def _average_SE3(Ts: list[np.ndarray]) -> np.ndarray:
    """Rough average: mean translation + Frobenius-closest rotation via SVD."""
    if not Ts:
        raise ValueError("no transforms to average")
    t = np.mean([T[:3, 3] for T in Ts], axis=0)
    Rs = [T[:3, :3] for T in Ts]
    R_avg = np.mean(Rs, axis=0)
    U, _, Vt = np.linalg.svd(R_avg)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1.0
        R = U @ Vt
    return _T_from_Rt(R, t)


def save_calibration(path: pathlib.Path, result: CalibResult) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as fh:
        json.dump(result.as_dict(), fh, indent=2)


def load_calibration(path: pathlib.Path) -> CalibResult | None:
    if not path.exists():
        return None
    with path.open() as fh:
        d = json.load(fh)
    return CalibResult(
        T_base_cam=np.asarray(d["T_base_cam"]),
        T_tool_card=np.asarray(d["T_tool_card"]),
        n_poses=int(d["n_poses"]),
        residuals_mm=list(d.get("residuals_mm", [])),
    )
