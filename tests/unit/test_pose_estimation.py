"""Unit tests for back-projection and hand-eye transform."""

from __future__ import annotations

import numpy as np
import pytest

from services.perception.pose_estimation import CameraIntrinsics, PoseEstimator


def _identity_transform() -> np.ndarray:
    return np.eye(4)


def _d435i_like_intrinsics() -> CameraIntrinsics:
    return CameraIntrinsics(fx=615.0, fy=615.0, cx=320.0, cy=240.0, width=640, height=480)


@pytest.mark.unit
def test_center_pixel_projects_along_optical_axis() -> None:
    K = _d435i_like_intrinsics()
    T = _identity_transform()
    pe = PoseEstimator(K, T)
    p = pe.pixel_to_camera_frame(K.cx, K.cy, depth_m=0.5)
    assert abs(p[0]) < 1e-9
    assert abs(p[1]) < 1e-9
    assert abs(p[2] - 0.5) < 1e-9


@pytest.mark.unit
def test_off_center_pixel_has_correct_xy() -> None:
    K = _d435i_like_intrinsics()
    T = _identity_transform()
    pe = PoseEstimator(K, T)
    # u = cx + 123.0 at depth 1 m → x = 123/fx
    p = pe.pixel_to_camera_frame(K.cx + 123.0, K.cy, depth_m=1.0)
    assert abs(p[0] - 123.0 / K.fx) < 1e-9
    assert abs(p[1]) < 1e-9
    assert abs(p[2] - 1.0) < 1e-9


@pytest.mark.unit
def test_base_link_with_non_identity_hand_eye() -> None:
    K = _d435i_like_intrinsics()
    # Camera is 0.5 m forward and 0.3 m above base_link, looking down along +z.
    T = np.eye(4)
    T[:3, 3] = [0.5, 0.0, 0.3]  # camera origin in base frame
    pe = PoseEstimator(K, T)
    p_base = pe.pixel_to_base(K.cx, K.cy, depth_m=0.25)
    # Camera optical z is forward; with identity rotation, z stays along base x? Actually this
    # test just verifies translation composition: base = T_base_cam @ [0,0,0.25,1]
    assert abs(p_base[0] - 0.5) < 1e-9
    assert abs(p_base[1]) < 1e-9
    assert abs(p_base[2] - (0.3 + 0.25)) < 1e-9


@pytest.mark.unit
def test_median_depth_around_handles_holes() -> None:
    depth = np.zeros((100, 100), dtype=np.uint16)
    # Put a few valid depth samples (mm) near (50,50)
    depth[48:53, 48:53] = 1000  # 1 m in mm
    med = PoseEstimator.median_depth_around(depth, u=50, v=50, half=3)
    assert med is not None
    assert abs(med - 1.0) < 1e-6


@pytest.mark.unit
def test_median_depth_returns_none_when_no_valid() -> None:
    depth = np.zeros((100, 100), dtype=np.uint16)
    med = PoseEstimator.median_depth_around(depth, u=50, v=50, half=3)
    assert med is None


@pytest.mark.unit
def test_bad_transform_shape_rejected() -> None:
    K = _d435i_like_intrinsics()
    with pytest.raises(ValueError, match="4x4"):
        PoseEstimator(K, np.eye(3))
