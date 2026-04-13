#!/usr/bin/env python3
"""Depth-based hand-eye calibration — closed-form, no PnP ambiguity.

Uses the D435i depth stream aligned to color. For each detected chessboard
corner, read depth, back-project to 3D in camera frame. Separately, compute
the 3D position of that corner in base frame using T_base_board (from the 3
touches). Then solve T_base_cam via 3D↔3D rigid registration (Umeyama SVD).

Pure math, no iterative solver, no planar ambiguity.
"""

from __future__ import annotations

import json
import pathlib
import sys

import cv2
import numpy as np

try:
    import pyrealsense2 as rs  # type: ignore
except ImportError:
    sys.stderr.write("pyrealsense2 not installed\n")
    sys.exit(2)

CALIB_DIR = pathlib.Path("/home/orin/work/fr5-vlm-cobot/calibration")


def compute_T_base_board(touches: dict) -> np.ndarray:
    """Orthonormal frame attached to the paper, origin at grid center."""
    p_base = {k: np.array(touches[k]["tcp_mm_deg"][:3]) / 1000.0 for k in ("bl", "br", "tl")}
    p_board = {k: np.array(touches[k]["board_local_m"]) for k in ("bl", "br", "tl")}
    ex = p_base["br"] - p_base["bl"]; ex /= np.linalg.norm(ex)
    y_raw = p_base["tl"] - p_base["bl"]
    ez = np.cross(ex, y_raw); ez /= np.linalg.norm(ez)
    ey = np.cross(ez, ex)
    R = np.column_stack([ex, ey, ez])
    centroid_base = sum(p_base.values()) / 3
    centroid_board = sum(p_board.values()) / 3
    origin_base = centroid_base - R @ centroid_board
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = origin_base
    return T


def umeyama(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Find R, t such that dst ≈ R @ src + t, with equal weights.

    Pure rigid (no scale). Returns (R, t, rms_residual_m).
    src, dst: (N, 3) arrays in metres.
    """
    src_c = src.mean(axis=0)
    dst_c = dst.mean(axis=0)
    src_0 = src - src_c
    dst_0 = dst - dst_c
    H = src_0.T @ dst_0
    U, S, Vt = np.linalg.svd(H)
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1
    R = Vt.T @ D @ U.T
    t = dst_c - R @ src_c
    residuals = np.linalg.norm((R @ src.T).T + t - dst, axis=1)
    return R, t, float(residuals.mean())


def main() -> int:
    touches = json.loads((CALIB_DIR / "three_touches.json").read_text())
    T_base_board = compute_T_base_board(touches)
    print(f"T_base_board origin (mm): {[round(v*1000,1) for v in T_base_board[:3, 3]]}")

    # Start RealSense, capture one aligned frame
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    profile = pipe.start(cfg)
    align = rs.align(rs.stream.color)
    try:
        # Force auto-exposure on the color sensor
        color_sensor = profile.get_device().first_color_sensor()
        if color_sensor.supports(rs.option.enable_auto_exposure):
            color_sensor.set_option(rs.option.enable_auto_exposure, 1)
        # Allow auto-exposure to settle — 60 frames ≈ 2 s
        for _ in range(60):
            frames = pipe.wait_for_frames()
        frames = align.process(frames)
        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()
        intr = color_frame.profile.as_video_stream_profile().get_intrinsics()
        fx, fy, cx, cy = intr.fx, intr.fy, intr.ppx, intr.ppy
        print(f"D435i intrinsics: fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f}")

        color = np.asanyarray(color_frame.get_data())
        depth = np.asanyarray(depth_frame.get_data())  # uint16, millimetres
        print(f"frames ok. depth range: {depth.min()} .. {depth.max()} mm (zeros are invalid)")

        # Save color for inspection
        cv2.imwrite("/tmp/calib/frame.jpg", color)

        # Detect chessboard
        gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
        ok, corners = cv2.findChessboardCornersSB(gray, (6, 4))
        if not ok:
            print("ERR: chessboard not detected")
            return 3
        corners = cv2.cornerSubPix(
            gray, corners, (11, 11), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.001),
        )
        print(f"detected {len(corners)} chessboard corners")
    finally:
        pipe.stop()

    # Compute 3D position of each corner in BASE frame (using T_base_board)
    sq = 0.040
    base_pts = []
    for j in range(4):
        for i in range(6):
            p_board = np.array([i*sq - 5*sq/2, j*sq - 3*sq/2, 0.0, 1.0])
            base_pts.append((T_base_board @ p_board)[:3])
    base_pts = np.asarray(base_pts)

    # For each corner, read depth (median in a 5x5 patch) and back-project to 3D in camera frame
    cam_pts, base_pts_used = [], []
    for i, c in enumerate(corners):
        u, v = int(round(c[0, 0])), int(round(c[0, 1]))
        # median depth in a 5x5 window, ignore zeros
        h, w = depth.shape
        u0, u1 = max(0, u-2), min(w, u+3)
        v0, v1 = max(0, v-2), min(h, v+3)
        patch = depth[v0:v1, u0:u1]
        valid = patch[patch > 0]
        if valid.size == 0:
            continue
        z_mm = float(np.median(valid))
        z_m = z_mm / 1000.0
        X = (u - cx) * z_m / fx
        Y = (v - cy) * z_m / fy
        cam_pts.append([X, Y, z_m])
        base_pts_used.append(base_pts[i])

    cam_pts = np.asarray(cam_pts)
    base_pts_used = np.asarray(base_pts_used)
    print(f"valid depth samples: {len(cam_pts)}/24 corners")
    if len(cam_pts) < 6:
        print("ERR: too few valid depth samples (board too far? wrong exposure?)")
        return 4

    # Rigid registration: cam_pts ≈ R @ base_pts + t  →  T_cam_base
    R_cb, t_cb, rms = umeyama(base_pts_used, cam_pts)
    T_cam_base = np.eye(4); T_cam_base[:3, :3] = R_cb; T_cam_base[:3, 3] = t_cb
    T_base_cam = np.linalg.inv(T_cam_base)
    cam_xyz = T_base_cam[:3, 3] * 1000.0

    print(f"\nRMS point-to-point residual: {rms*1000:.2f} mm")
    print(f"Camera position in base frame (mm): [{cam_xyz[0]:.1f}, {cam_xyz[1]:.1f}, {cam_xyz[2]:.1f}]")
    print(f"  horizontal distance: {np.linalg.norm(cam_xyz[:2]):.1f} mm")
    print(f"  height above base:   {cam_xyz[2]:.1f} mm")

    payload = {
        "T_base_cam": T_base_cam.tolist(),
        "T_base_board": T_base_board.tolist(),
        "method": "RealSense depth + chessboard corners + Umeyama 3D↔3D rigid registration",
        "rms_residual_mm": float(rms * 1000),
        "n_points": len(cam_pts),
        "inferred_camera_xyz_mm_base": cam_xyz.tolist(),
        "horizontal_distance_mm": float(np.linalg.norm(cam_xyz[:2])),
        "height_above_base_mm": float(cam_xyz[2]),
        "intrinsics": {"fx": fx, "fy": fy, "cx": cx, "cy": cy},
    }
    (CALIB_DIR / "hand_eye.json").write_text(json.dumps(payload, indent=2))
    print(f"saved {CALIB_DIR / 'hand_eye.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
