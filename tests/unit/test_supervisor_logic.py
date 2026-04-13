"""Unit tests for the supervisor logic — pure function, no ROS."""

from __future__ import annotations

import pytest

from services.supervisor.safety_supervisor import (
    LAB_WORKSPACE_BOX,
    Snapshot,
    SupervisorConfig,
    SupervisorLogic,
    SupervisorResult,
    Track,
    TRACK_A_DEFAULT,
    WorkspaceBox,
)


def _ok_snap_a() -> Snapshot:
    return Snapshot(
        now_monotonic=1000.0,
        tcp_xyz_m=(0.40, 0.00, 0.30),
        tcp_speed_m_s=0.03,
        joint_state_age_s=0.010,
        camera_color_age_s=0.030,
        camera_depth_age_s=0.030,
        tfluna_age_s=None,
        tfluna_distance_m=None,
        tf_age_s=0.020,
        motor_current_max_a=1.0,
        emergency_stop=False,
        error_code=0,
    )


@pytest.mark.unit
def test_happy_path_track_a_allows_motion() -> None:
    v = SupervisorLogic(TRACK_A_DEFAULT).evaluate(_ok_snap_a())
    assert v.decision is SupervisorResult.GO, v.reasons


@pytest.mark.unit
def test_estop_blocks_motion() -> None:
    s = _ok_snap_a()
    s.emergency_stop = True
    v = SupervisorLogic(TRACK_A_DEFAULT).evaluate(s)
    assert v.decision is SupervisorResult.STOP
    assert any("emergency_stop" in r for r in v.reasons)


@pytest.mark.unit
def test_workspace_violation_blocks() -> None:
    s = _ok_snap_a()
    s.tcp_xyz_m = (0.90, 0.0, 0.3)  # outside xmax=0.70
    v = SupervisorLogic(TRACK_A_DEFAULT).evaluate(s)
    assert v.decision is SupervisorResult.STOP
    assert any("workspace" in r for r in v.reasons)


@pytest.mark.unit
def test_velocity_cap_blocks() -> None:
    s = _ok_snap_a()
    s.tcp_speed_m_s = 0.20  # >5 cm/s cap
    v = SupervisorLogic(TRACK_A_DEFAULT).evaluate(s)
    assert v.decision is SupervisorResult.STOP
    assert any("cart_speed" in r for r in v.reasons)


@pytest.mark.unit
def test_stale_joint_state_blocks() -> None:
    s = _ok_snap_a()
    s.joint_state_age_s = 0.50
    v = SupervisorLogic(TRACK_A_DEFAULT).evaluate(s)
    assert v.decision is SupervisorResult.STOP
    assert any("joint_state_stale" in r for r in v.reasons)


@pytest.mark.unit
def test_track_b_standoff_below_min_blocks() -> None:
    cfg = SupervisorConfig(
        track=Track.B,
        workspace_box=LAB_WORKSPACE_BOX,
        max_cart_speed_m_s=0.10,
        wall_standoff_min_m=0.10,
        wall_standoff_max_m=0.30,
    )
    s = _ok_snap_a()
    s.tfluna_age_s = 0.005
    s.tfluna_distance_m = 0.05  # below min
    v = SupervisorLogic(cfg).evaluate(s)
    assert v.decision is SupervisorResult.STOP
    assert any("tfluna_below_standoff_min" in r for r in v.reasons)


@pytest.mark.unit
def test_track_b_ok_when_standoff_within_envelope() -> None:
    cfg = SupervisorConfig(
        track=Track.B,
        workspace_box=LAB_WORKSPACE_BOX,
        max_cart_speed_m_s=0.10,
        wall_standoff_min_m=0.10,
        wall_standoff_max_m=0.30,
    )
    s = _ok_snap_a()
    s.tfluna_age_s = 0.005
    s.tfluna_distance_m = 0.18
    v = SupervisorLogic(cfg).evaluate(s)
    assert v.decision is SupervisorResult.GO, v.reasons


@pytest.mark.unit
def test_motor_current_spike_blocks() -> None:
    s = _ok_snap_a()
    s.motor_current_max_a = 15.0
    v = SupervisorLogic(TRACK_A_DEFAULT).evaluate(s)
    assert v.decision is SupervisorResult.STOP
    assert any("motor_current_spike" in r for r in v.reasons)


@pytest.mark.unit
def test_workspace_box_contains() -> None:
    box = WorkspaceBox(0, 1, 0, 1, 0, 1)
    assert box.contains(0.5, 0.5, 0.5)
    assert not box.contains(1.5, 0.5, 0.5)
    assert box.contains(0.0, 0.0, 0.0)  # inclusive
