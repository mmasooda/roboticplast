#!/usr/bin/env python3
"""One-shot hand-eye calibration using a checkerboard on the wall.

Inputs:
  --square-mm   side length of one square (measured with ruler)
  --cols --rows inner corners (default 6x4 for our A4)
  --board-x --board-y --board-z  board CENTER position in base_link (mm)
  --board-yaw   yaw rotation of the board plane about base-Z (deg)
                0  = board normal points in -Y direction  (faces the arm from the +Y side)
                90 = board normal points in -X direction  (faces the arm from the +X side)
  --intrinsics  json: {fx, fy, cx, cy, w, h, dist}

Writes calibration/hand_eye.json:
  T_base_cam (4x4)
  T_cam_board (4x4)
  reprojection_error_px
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
from typing import Any

import cv2
import numpy as np


def _rz(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=np.float64)


def _T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).flatten()
    return T


def detect_board_corners(image: np.ndarray, cols: int, rows: int) -> np.ndarray | None:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCornersSB(gray, (cols, rows))
    if not ok:
        ok, corners = cv2.findChessboardCorners(
            gray, (cols, rows),
            flags=cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE,
        )
    if not ok:
        return None
    corners = cv2.cornerSubPix(
        gray, corners, (11, 11), (-1, -1),
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001),
    )
    return corners


def board_object_points_m(cols: int, rows: int, square_mm: float) -> np.ndarray:
    s = square_mm / 1000.0
    pts = np.zeros((cols * rows, 3), dtype=np.float64)
    k = 0
    for j in range(rows):
        for i in range(cols):
            pts[k] = [i * s, j * s, 0.0]
            k += 1
    # Re-center so the board origin is at the grid CENTER (simpler pose math).
    cx = (cols - 1) * s / 2.0
    cy = (rows - 1) * s / 2.0
    pts[:, 0] -= cx
    pts[:, 1] -= cy
    return pts


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--frame", default="/tmp/calib/frame.jpg")
    ap.add_argument("--cols", type=int, default=6)
    ap.add_argument("--rows", type=int, default=4)
    ap.add_argument("--square-mm", type=float, required=True)
    ap.add_argument("--board-x", type=float, default=0.0, help="board center X in base (mm)")
    ap.add_argument("--board-y", type=float, default=410.0, help="board center Y in base (mm)")
    ap.add_argument("--board-z", type=float, default=300.0, help="board center Z in base (mm)")
    ap.add_argument("--board-yaw", type=float, default=0.0, help="board Z rotation (deg)")
    ap.add_argument("--fx", type=float, default=615.0)
    ap.add_argument("--fy", type=float, default=615.0)
    ap.add_argument("--cx", type=float, default=320.0)
    ap.add_argument("--cy", type=float, default=240.0)
    ap.add_argument("--out", default="/home/orin/work/fr5-vlm-cobot/calibration/hand_eye.json")
    args = ap.parse_args()

    img = cv2.imread(args.frame)
    if img is None:
        print(f"ERR: cannot read {args.frame}", file=sys.stderr)
        return 2
    H, W = img.shape[:2]

    corners = detect_board_corners(img, args.cols, args.rows)
    if corners is None:
        print("ERR: board not detected in this frame", file=sys.stderr)
        return 3
    print(f"detected {len(corners)} corners in {W}x{H} frame")

    obj = board_object_points_m(args.cols, args.rows, args.square_mm)
    K = np.array([[args.fx, 0, args.cx], [0, args.fy, args.cy], [0, 0, 1]], dtype=np.float64)
    dist = np.zeros(5, dtype=np.float64)

    ok, rvec, tvec = cv2.solvePnP(obj, corners, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        print("ERR: solvePnP failed", file=sys.stderr)
        return 4

    R_cam_board, _ = cv2.Rodrigues(rvec)
    t_cam_board = tvec.flatten()   # metres
    T_cam_board = _T(R_cam_board, t_cam_board)
    print(f"T_cam_board translation (mm): "
          f"[{t_cam_board[0]*1000:.1f}, {t_cam_board[1]*1000:.1f}, {t_cam_board[2]*1000:.1f}]")
    print(f"T_cam_board rotation (Rodrigues deg): "
          f"[{math.degrees(rvec[0][0]):.1f}, {math.degrees(rvec[1][0]):.1f}, {math.degrees(rvec[2][0]):.1f}]")

    # Build T_base_board from user's description.
    # Convention: with yaw=0, board plane is XZ of board frame aligned such that
    # board's +Z (out-of-board normal) points toward -Y in base (i.e., faces the arm).
    # We rotate a canonical "board on XY plane of base" so its normal points -Y, then
    # apply yaw about base-Z for other facings.
    R_flip = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=np.float64)  # rot X by -90°: board XY→base XZ, normal +Y
    # We want normal to face the arm. If board is at +Y and facing back → normal -Y.
    # Achieve that by another 180° about Z on the board frame.
    R_face = np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]], dtype=np.float64)
    R_bb = _rz(args.board_yaw) @ R_flip @ R_face
    t_bb = np.array([args.board_x, args.board_y, args.board_z]) / 1000.0
    T_base_board = _T(R_bb, t_bb)

    # T_base_cam = T_base_board @ inv(T_cam_board)
    T_base_cam = T_base_board @ np.linalg.inv(T_cam_board)
    cam_xyz_mm = T_base_cam[:3, 3] * 1000.0
    print(f"\n==> inferred camera position in base frame (mm): "
          f"[{cam_xyz_mm[0]:.1f}, {cam_xyz_mm[1]:.1f}, {cam_xyz_mm[2]:.1f}]")
    # Euler approximation for reporting
    sy = math.sqrt(T_base_cam[0, 0]**2 + T_base_cam[1, 0]**2)
    roll = math.degrees(math.atan2(T_base_cam[2, 1], T_base_cam[2, 2]))
    pitch = math.degrees(math.atan2(-T_base_cam[2, 0], sy))
    yaw = math.degrees(math.atan2(T_base_cam[1, 0], T_base_cam[0, 0]))
    print(f"==> inferred camera orientation RPY (deg): [{roll:.1f}, {pitch:.1f}, {yaw:.1f}]")

    # Reprojection error
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    err_px = float(np.linalg.norm(proj.reshape(-1, 2) - corners.reshape(-1, 2), axis=1).mean())
    print(f"reprojection error: {err_px:.3f} px")

    # Draw overlay + board axes
    vis = img.copy()
    vis = cv2.drawChessboardCorners(vis, (args.cols, args.rows), corners, True)
    axes_3d = np.float64([[0, 0, 0], [0.08, 0, 0], [0, 0.08, 0], [0, 0, 0.08]]).reshape(-1, 3)
    axes_2d, _ = cv2.projectPoints(axes_3d, rvec, tvec, K, dist)
    a = axes_2d.reshape(-1, 2).astype(int)
    cv2.line(vis, a[0], a[1], (0, 0, 255), 3)  # +X red
    cv2.line(vis, a[0], a[2], (0, 255, 0), 3)  # +Y green
    cv2.line(vis, a[0], a[3], (255, 0, 0), 3)  # +Z blue (out of board)
    cv2.putText(vis, f"cam @ base (mm): [{cam_xyz_mm[0]:.0f}, {cam_xyz_mm[1]:.0f}, {cam_xyz_mm[2]:.0f}]",
                (5, H - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.putText(vis, f"reproj err: {err_px:.2f} px", (5, H - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.imwrite("/tmp/calib/latest.jpg", vis)

    out_path = pathlib.Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "T_base_cam": T_base_cam.tolist(),
        "T_cam_board": T_cam_board.tolist(),
        "T_base_board": T_base_board.tolist(),
        "reprojection_error_px": err_px,
        "inferred_camera_xyz_mm_base": cam_xyz_mm.tolist(),
        "inferred_camera_rpy_deg_base": [roll, pitch, yaw],
        "square_mm": args.square_mm,
        "board_grid": [args.cols, args.rows],
        "intrinsics": {"fx": args.fx, "fy": args.fy, "cx": args.cx, "cy": args.cy},
        "board_center_base_mm": [args.board_x, args.board_y, args.board_z],
        "board_yaw_deg": args.board_yaw,
    }
    out_path.write_text(json.dumps(payload, indent=2))
    print(f"\nsaved calibration to {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
