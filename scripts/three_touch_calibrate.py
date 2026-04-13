#!/usr/bin/env python3
"""3-touch hand-eye calibration — no assumptions about where the board is.

Operator jogs the FR5 so the TCP tip touches 3 known checkerboard corners,
one at a time. We record the TCP pose at each touch via GetActualTCPPose,
build T_base_board analytically, then combine with PnP T_cam_board → T_base_cam.

Usage:
    # Position the arm so the TCP tip is touching the CHECKERBOARD's BOTTOM-LEFT
    # (the corner that is the outermost corner of the grid, furthest left+down
    # when looking at the board from the camera's perspective). Then run:
    python3 scripts/three_touch_calibrate.py record bl

    # Now move the TCP to touch the BOTTOM-RIGHT corner:
    python3 scripts/three_touch_calibrate.py record br

    # Finally the TOP-LEFT corner:
    python3 scripts/three_touch_calibrate.py record tl

    # Solve:
    python3 scripts/three_touch_calibrate.py solve

Board frame convention (matches the PnP output):
    - origin at grid center
    - +X along board's horizontal (from BL towards BR)
    - +Y along board's vertical (from BL towards TL)
    - +Z out-of-plane (toward camera)
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
import xmlrpc.client

import cv2
import numpy as np

CALIB_DIR = pathlib.Path("/home/orin/work/fr5-vlm-cobot/calibration")
TOUCHES = CALIB_DIR / "three_touches.json"
HAND_EYE = CALIB_DIR / "hand_eye.json"

COLS, ROWS, SQUARE_MM = 6, 4, 40.0  # board grid

# Paper corners (measured from the 3 touches on 2026-04-13):
# BL→BR = 207 mm, BL→TL = 260 mm.  Assume grid center coincides with paper center.
PAPER_W_MM = 207.0   # BL→BR horizontal span
PAPER_H_MM = 250.0   # BL→TL vertical span


def fr5_tcp() -> tuple[float, float, float, float, float, float]:
    s = xmlrpc.client.ServerProxy("http://192.168.58.2:20003/RPC2", allow_none=True)
    r = s.GetActualTCPPose(0)
    if r[0] != 0 or len(r) < 7:
        raise RuntimeError(f"GetActualTCPPose failed: {r}")
    return tuple(float(x) for x in r[1:7])


def board_corner_position(cols: int, rows: int, sq: float, which: str) -> np.ndarray:
    """Return (x, y, z) in BOARD frame (metres) for the named PAPER corner.

    Board frame origin is at grid center. Paper is centered on grid with
    dimensions PAPER_W_MM × PAPER_H_MM. Touching paper corners is more
    practical than inner-grid corners (they're unambiguous edges).
    """
    w = PAPER_W_MM / 1000.0 / 2.0
    h = PAPER_H_MM / 1000.0 / 2.0
    return {
        "bl": np.array([-w, -h, 0.0]),
        "br": np.array([+w, -h, 0.0]),
        "tl": np.array([-w, +h, 0.0]),
        "tr": np.array([+w, +h, 0.0]),
    }[which]


def record(which: str) -> None:
    tcp = fr5_tcp()
    data = {}
    if TOUCHES.exists():
        data = json.loads(TOUCHES.read_text())
    data[which] = {
        "tcp_mm_deg": list(tcp),
        "board_local_m": board_corner_position(COLS, ROWS, SQUARE_MM / 1000.0, which).tolist(),
    }
    CALIB_DIR.mkdir(exist_ok=True)
    TOUCHES.write_text(json.dumps(data, indent=2))
    print(f"recorded '{which}' touch:")
    print(f"  TCP (mm, deg): [{tcp[0]:.1f}, {tcp[1]:.1f}, {tcp[2]:.1f}, {tcp[3]:.1f}, {tcp[4]:.1f}, {tcp[5]:.1f}]")
    print(f"  board-local position (mm): {data[which]['board_local_m']}")


def solve() -> None:
    if not TOUCHES.exists():
        print("ERR: no touches recorded yet. Run `record bl`, `record br`, `record tl` first.", file=sys.stderr)
        sys.exit(2)
    touches = json.loads(TOUCHES.read_text())
    need = {"bl", "br", "tl"}
    missing = need - set(touches.keys())
    if missing:
        print(f"ERR: missing touches {missing}", file=sys.stderr)
        sys.exit(2)

    # TCP tip positions in base frame (metres)
    p_base = {
        k: np.array(touches[k]["tcp_mm_deg"][:3]) / 1000.0 for k in need
    }
    # Same corners in board frame (metres)
    p_board = {
        k: np.array(touches[k]["board_local_m"]) for k in need
    }

    # Build the transform T_base_board from the 3 correspondences.
    # Using BL as origin: base_X = (BR - BL)/|.|, base_Y = orth(TL - BL, base_X).
    ex_base = p_base["br"] - p_base["bl"]
    ex_base = ex_base / np.linalg.norm(ex_base)
    y_raw = p_base["tl"] - p_base["bl"]
    ez_base = np.cross(ex_base, y_raw)
    ez_base = ez_base / np.linalg.norm(ez_base)
    ey_base = np.cross(ez_base, ex_base)
    R_base_board = np.column_stack([ex_base, ey_base, ez_base])
    # Origin of board frame is at CENTER, not BL.
    origin_base = (p_base["bl"] + p_base["br"] + p_base["tl"]) / 3.0  # centroid of 3 touches
    # Correction: centroid of 3 OUTER corners vs grid CENTER
    centroid_board = (p_board["bl"] + p_board["br"] + p_board["tl"]) / 3.0  # board-frame centroid
    # grid center is at origin by definition; shift by -centroid_board in base
    origin_base = origin_base - R_base_board @ centroid_board

    T_base_board = np.eye(4)
    T_base_board[:3, :3] = R_base_board
    T_base_board[:3, 3] = origin_base
    print(f"T_base_board translation (mm): [{origin_base[0]*1000:.1f}, {origin_base[1]*1000:.1f}, {origin_base[2]*1000:.1f}]")
    print(f"T_base_board rotation (columns ex,ey,ez):")
    for i, col in enumerate(("ex", "ey", "ez")):
        v = R_base_board[:, i]
        print(f"  {col}: [{v[0]:.3f}, {v[1]:.3f}, {v[2]:.3f}]")

    # Now PnP the latest frame to get T_cam_board, then T_base_cam.
    frame = cv2.imread("/tmp/calib/frame.jpg")
    if frame is None:
        print("ERR: no /tmp/calib/frame.jpg — call camera snapshot first.", file=sys.stderr)
        sys.exit(2)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCornersSB(gray, (COLS, ROWS))
    if not ok:
        ok, corners = cv2.findChessboardCorners(
            gray, (COLS, ROWS),
            flags=cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE,
        )
    if not ok:
        print("ERR: board not detected in current frame.", file=sys.stderr)
        sys.exit(3)
    corners = cv2.cornerSubPix(
        gray, corners, (11, 11), (-1, -1),
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.001),
    )

    # D435i factory intrinsics (query via pyrealsense2, cached in calibration/d435i_intrinsics.json)
    intr_path = CALIB_DIR / "d435i_intrinsics.json"
    if intr_path.exists():
        intr = json.loads(intr_path.read_text())
        FX, FY = float(intr["fx"]), float(intr["fy"])
        CX, CY = float(intr["cx"]), float(intr["cy"])
        DIST = np.asarray(intr.get("coeffs", [0, 0, 0, 0, 0]), dtype=np.float64)
        print(f"using D435i factory intrinsics: fx={FX:.2f} fy={FY:.2f} cx={CX:.2f} cy={CY:.2f}")
    else:
        FX = FY = 540.0; CX, CY = 320.0, 240.0; DIST = np.zeros(5)
        print(f"WARN: no factory intrinsics file; using fallback fx={FX}")
    K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]], dtype=np.float64)
    obj = np.zeros((COLS * ROWS, 3))
    k = 0
    sq = SQUARE_MM / 1000.0
    for j in range(ROWS):
        for i in range(COLS):
            obj[k] = [i * sq, j * sq, 0.0]
            k += 1
    obj[:, 0] -= (COLS - 1) * sq / 2
    obj[:, 1] -= (ROWS - 1) * sq / 2
    # Planar targets (checkerboard) have an IPPE sign ambiguity — solvePnPGeneric
    # returns BOTH valid poses. Pick the one whose camera-in-base Z is positive
    # (camera above base), because the user confirmed the camera is above the arm.
    num_sols, rvecs, tvecs, errs = cv2.solvePnPGeneric(
        obj, corners, K, DIST, flags=cv2.SOLVEPNP_IPPE
    )
    print(f"PnP returned {num_sols} candidate poses (IPPE planar ambiguity)")
    T_cam_boards = []
    T_base_cams = []
    for i in range(num_sols):
        R_cb, _ = cv2.Rodrigues(rvecs[i])
        T_cb = np.eye(4); T_cb[:3, :3] = R_cb; T_cb[:3, 3] = tvecs[i].flatten()
        T_bc = T_base_board @ np.linalg.inv(T_cb)
        T_cam_boards.append(T_cb)
        T_base_cams.append(T_bc)
        cam_xyz = T_bc[:3, 3] * 1000.0
        print(f"  candidate {i}: camera at base (mm) "
              f"[{cam_xyz[0]:.0f}, {cam_xyz[1]:.0f}, {cam_xyz[2]:.0f}]  "
              f"reproj_err={float(errs[i][0]):.2f} px")
    # Pick the one with Z > 0 (camera above base). If both > 0, pick smaller reproj_err.
    picked = None
    for i in range(num_sols):
        if T_base_cams[i][2, 3] > 0:
            picked = i
            break
    if picked is None:
        print("WARN: neither candidate has camera above base; picking lowest reproj_err")
        picked = int(np.argmin([float(errs[i][0]) for i in range(num_sols)]))
    T_cam_board = T_cam_boards[picked]
    T_base_cam = T_base_cams[picked]
    rvec, tvec = rvecs[picked], tvecs[picked]
    cam_xyz = T_base_cam[:3, 3] * 1000.0
    print(f"\n==> picked candidate {picked} — T_base_cam translation (mm): "
          f"[{cam_xyz[0]:.1f}, {cam_xyz[1]:.1f}, {cam_xyz[2]:.1f}]")

    # Save
    payload = {
        "T_base_cam": T_base_cam.tolist(),
        "T_base_board": T_base_board.tolist(),
        "T_cam_board": T_cam_board.tolist(),
        "touches": touches,
        "intrinsics_used": {"fx": FX, "fy": FX, "cx": 320, "cy": 240},
        "method": "3-touch precision",
        "inferred_camera_xyz_mm_base": cam_xyz.tolist(),
    }
    HAND_EYE.write_text(json.dumps(payload, indent=2))
    print(f"saved {HAND_EYE}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["record", "solve"])
    ap.add_argument("corner", nargs="?", choices=["bl", "br", "tl", "tr"])
    args = ap.parse_args()
    if args.cmd == "record":
        if not args.corner:
            print("ERR: record needs a corner name (bl/br/tl/tr)", file=sys.stderr)
            return 2
        record(args.corner)
    elif args.cmd == "solve":
        solve()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
