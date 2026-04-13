"""Unit tests for FR5 client — mocked XML-RPC, no hardware."""

from __future__ import annotations

import pytest

from services.fairino_client.fr5_client import FR5Client, FR5Error
from services.fairino_client.methods import (
    CONTROL_METHODS,
    IO_METHODS,
    MOTION_METHODS,
    READ_ONLY_METHODS,
    is_motion_method,
    is_read_only,
)


class _FakeProxy:
    def __init__(self, responses: dict[str, object]) -> None:
        self._responses = responses
        self.calls: list[tuple[str, tuple[object, ...]]] = []

    def __getattr__(self, name: str):
        def method(*args: object) -> object:
            self.calls.append((name, args))
            if name not in self._responses:
                raise AttributeError(f"No fake response for {name}")
            return self._responses[name]

        return method


@pytest.fixture
def client_with_fake() -> tuple[FR5Client, _FakeProxy]:
    c = FR5Client(ip="127.0.0.1")
    fake = _FakeProxy(
        {
            "GetSDKVersion": [0, "SDK 1.0.0.0"],
            "GetControllerIP": [0, "192.168.58.2"],
            "GetRobotSN": [0, "FR5-TEST-0001"],
            "GetRobotErrorCode": [0],
            "GetRobotEmergencyStopState": [0, 0],
            "GetRobotMotionDone": [0, 1],
            "GetActualJointPosDegree": [0, 0.0, -90.0, 90.0, 0.0, 0.0, 0.0],
            "GetActualTCPPose": [0, 100.0, 200.0, 300.0, 0.0, 0.0, 0.0],
            "ResetAllError": [0],
            "GetDI": [0, 1],
            "SetDO": [0],
            "StopMotion": [0],
            "MoveJ": [0],
        }
    )
    c._proxy = fake  # inject  # noqa: SLF001
    return c, fake


@pytest.mark.unit
def test_get_sdk_version(client_with_fake: tuple[FR5Client, _FakeProxy]) -> None:
    c, _ = client_with_fake
    assert c.get_sdk_version() == "SDK 1.0.0.0"


@pytest.mark.unit
def test_get_controller_ip(client_with_fake: tuple[FR5Client, _FakeProxy]) -> None:
    c, _ = client_with_fake
    assert c.get_controller_ip() == "192.168.58.2"


@pytest.mark.unit
def test_snapshot_fields(client_with_fake: tuple[FR5Client, _FakeProxy]) -> None:
    c, _ = client_with_fake
    snap = c.snapshot()
    assert snap.joint_positions_deg == (0.0, -90.0, 90.0, 0.0, 0.0, 0.0)
    assert snap.tcp_pose_mm_deg == (100.0, 200.0, 300.0, 0.0, 0.0, 0.0)
    assert snap.error_code == 0
    assert snap.emergency_stop is False
    assert snap.motion_done is True


@pytest.mark.unit
def test_move_j_blocked_without_gates(client_with_fake: tuple[FR5Client, _FakeProxy]) -> None:
    c, _ = client_with_fake
    with pytest.raises(RuntimeError, match="blocked"):
        c.move_j((0, 0, 0, 0, 0, 0))


@pytest.mark.unit
def test_move_j_allowed_with_both_gates(client_with_fake: tuple[FR5Client, _FakeProxy]) -> None:
    c, fake = client_with_fake
    c.enable_motion_commands()
    assert c.move_j((0, -90, 90, 0, 0, 0), allow_motion=True) == 0
    assert any(call[0] == "MoveJ" for call in fake.calls)


@pytest.mark.unit
def test_set_do_blocked_without_motion_enable(client_with_fake: tuple[FR5Client, _FakeProxy]) -> None:
    c, _ = client_with_fake
    with pytest.raises(RuntimeError, match="blocked"):
        c.set_do(0, True)


@pytest.mark.unit
def test_stop_motion_always_allowed(client_with_fake: tuple[FR5Client, _FakeProxy]) -> None:
    c, _ = client_with_fake
    assert c.stop_motion() == 0


@pytest.mark.unit
def test_method_catalogues_disjoint() -> None:
    assert READ_ONLY_METHODS.isdisjoint(MOTION_METHODS)
    assert READ_ONLY_METHODS.isdisjoint(IO_METHODS)
    assert MOTION_METHODS.isdisjoint(IO_METHODS)
    assert MOTION_METHODS.isdisjoint(CONTROL_METHODS)


@pytest.mark.unit
def test_method_classifiers() -> None:
    assert is_read_only("GetSDKVersion")
    assert not is_read_only("MoveJ")
    assert is_motion_method("MoveJ")
    assert not is_motion_method("GetSDKVersion")
