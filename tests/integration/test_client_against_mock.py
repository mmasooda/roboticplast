"""Integration test — real FR5Client over socket against in-process mock server.

This exercises the XML-RPC wire path, including error-code unpacking and
motion gates, with no hardware.
"""

from __future__ import annotations

import time

import pytest

from services.fairino_client import FR5Client

from .mock_fr5_server import MockFR5, run


@pytest.fixture(scope="module")
def mock_server():  # noqa: ANN201
    srv, thread, state = run(host="127.0.0.1", port=23003)  # non-standard port
    time.sleep(0.1)
    yield state
    srv.shutdown()


@pytest.mark.integration
def test_round_trip_read_only(mock_server: MockFR5) -> None:
    with FR5Client(ip="127.0.0.1", port=23003) as c:
        assert "mock" in c.get_sdk_version().lower()
        assert c.get_controller_ip() == "127.0.0.1"
        assert c.get_robot_sn() == "MOCK-FR5-0001"
        joints = c.get_joint_positions_deg()
        assert len(joints) == 6
        assert joints == (0.0, -90.0, 90.0, 0.0, 0.0, 0.0)


@pytest.mark.integration
def test_move_j_gates_block(mock_server: MockFR5) -> None:
    with FR5Client(ip="127.0.0.1", port=23003) as c:
        mock_server.move_log.clear()
        with pytest.raises(RuntimeError, match="blocked"):
            c.move_j((0, 0, 0, 0, 0, 0))
        assert mock_server.move_log == []


@pytest.mark.integration
def test_move_j_with_gates_reaches_server(mock_server: MockFR5) -> None:
    with FR5Client(ip="127.0.0.1", port=23003) as c:
        mock_server.move_log.clear()
        c.enable_motion_commands()
        rc = c.move_j((10, -80, 85, 0, 0, 0), allow_motion=True)
        assert rc == 0
        assert len(mock_server.move_log) == 1
        assert mock_server.move_log[0][0] == "MoveJ"
        assert mock_server.move_log[0][1] == (10, -80, 85, 0, 0, 0)


@pytest.mark.integration
def test_stop_motion_always_works(mock_server: MockFR5) -> None:
    with FR5Client(ip="127.0.0.1", port=23003) as c:
        assert c.stop_motion() == 0
