"""End-to-end test — "move the water bottle 10 cm right at 3 cm/s".

Uses:
  - In-process mock FR5 XML-RPC server
  - Mocked LLM (returns a scripted tool-call sequence)
  - In-process orchestrator with real argument clamping + supervisor
  - `_AlwaysOKSupervisor`

This is the MVP path for Track A. Proves that a natural-language command
flows end-to-end: user text → LLM → orchestrator → clamped → supervised →
dispatched to a motion backend that talks to a real-wire XML-RPC mock.
"""

from __future__ import annotations

import time
from typing import Any
from unittest.mock import MagicMock

import pytest

from services.fairino_client import FR5Client
from services.orchestrator.llm_client import ToolCall
from services.orchestrator.orchestrator import (
    MotionBackend,
    Orchestrator,
    OrchestratorConfig,
    PerceptionBackend,
    SupervisorGate,
)

from .mock_fr5_server import MockFR5, run


class _AlwaysOK:
    def motion_enabled(self) -> bool:
        return True

    def reason(self) -> str:
        return ""


class _FR5MotionBackend:
    """Adapter: orchestrator MotionBackend → real FR5Client (against mock server)."""

    def __init__(self, client: FR5Client) -> None:
        self._client = client
        self._client.enable_motion_commands()
        # Track A safety: a single reduced-velocity joint-space home pose is a safe proxy
        # for "move 10 cm right" during this wiring test. The real implementation will
        # compute IK and issue MoveL; here we only verify that motion is dispatched
        # with clamped parameters and that the supervisor was respected.

    def move_object(
        self,
        object_name: str,
        dx_m: float,
        dy_m: float,
        dz_m: float,
        speed_m_s: float,
    ) -> dict[str, Any]:
        # For this test, just issue a tiny MoveJ so we can assert the server saw it.
        rc = self._client.move_j((0, -90, 90, 0, 0, 0), allow_motion=True, speed_pct=5.0)
        return {
            "dispatched": True, "rc": rc,
            "object_name": object_name,
            "dx_m": dx_m, "dy_m": dy_m, "dz_m": dz_m, "speed_m_s": speed_m_s,
        }

    def abort(self) -> dict[str, Any]:
        rc = self._client.stop_motion()
        return {"status": "aborted", "rc": rc}

    def set_spray(self, on: bool) -> dict[str, Any]:
        raise NotImplementedError("Track A has no spray")

    def set_lift_height(self, height_m: float) -> dict[str, Any]:
        raise NotImplementedError("Track A has no lift column")


class _StubPerception:
    def locate_object(self, name: str) -> list[dict[str, Any]]:
        if name.lower() in ("water bottle", "bottle"):
            return [
                {
                    "label": "water bottle",
                    "confidence": 0.87,
                    "pose_base_link": [0.42, 0.05, 0.18],
                }
            ]
        return []

    def describe_scene(self) -> str:
        return "tabletop: water bottle, credit card"


@pytest.fixture(scope="module")
def live_mock_server():  # noqa: ANN201
    srv, _, state = run(host="127.0.0.1", port=24003)
    time.sleep(0.1)
    yield state
    srv.shutdown()


@pytest.mark.integration
def test_move_bottle_10cm_right_3cms(live_mock_server: MockFR5) -> None:
    client = FR5Client(ip="127.0.0.1", port=24003)
    client.connect()
    motion = _FR5MotionBackend(client)

    # LLM is scripted: user text → `move_object` tool call with 10 cm dx @ 3 cm/s.
    llm = MagicMock()
    llm.complete_tool_call = MagicMock(
        return_value=ToolCall(
            name="move_object",
            arguments={
                "object_name": "water bottle",
                "dx_m": 0.10,
                "dy_m": 0.0,
                "dz_m": 0.0,
                "speed_m_s": 0.03,
            },
        )
    )

    orch = Orchestrator(
        llm=llm, motion=motion, perception=_StubPerception(), supervisor=_AlwaysOK(),
        config=OrchestratorConfig(track="A"),
    )

    result = orch.handle("move the water bottle 10 cm right at 3 cm/s")

    assert result.error is None, result
    assert result.tool_result is not None
    assert result.tool_result["dispatched"] is True
    assert result.tool_result["rc"] == 0
    assert result.tool_call.arguments["dx_m"] == 0.10
    assert result.tool_call.arguments["speed_m_s"] == 0.03

    # And the mock server recorded the actual MoveJ call.
    assert len(live_mock_server.move_log) == 1
    assert live_mock_server.move_log[0][0] == "MoveJ"


@pytest.mark.integration
def test_emergency_word_aborts_without_calling_llm(live_mock_server: MockFR5) -> None:
    client = FR5Client(ip="127.0.0.1", port=24003)
    client.connect()
    motion = _FR5MotionBackend(client)

    llm = MagicMock()
    orch = Orchestrator(
        llm=llm, motion=motion, perception=_StubPerception(), supervisor=_AlwaysOK(),
        config=OrchestratorConfig(track="A"),
    )

    result = orch.handle("STOP")
    assert result.tool_call is not None and result.tool_call.name == "abort"
    assert result.tool_result == {"status": "aborted", "rc": 0}
    llm.complete_tool_call.assert_not_called()


@pytest.mark.integration
def test_excessive_speed_refused_before_reaching_server(live_mock_server: MockFR5) -> None:
    client = FR5Client(ip="127.0.0.1", port=24003)
    client.connect()
    motion = _FR5MotionBackend(client)
    live_mock_server.move_log.clear()

    llm = MagicMock()
    llm.complete_tool_call = MagicMock(
        return_value=ToolCall(
            name="move_object",
            arguments={
                "object_name": "bottle",
                "dx_m": 0.10, "dy_m": 0.0, "dz_m": 0.0,
                "speed_m_s": 1.00,  # 100 cm/s — way beyond 5 cm/s cap for Track A
            },
        )
    )
    orch = Orchestrator(
        llm=llm, motion=motion, perception=_StubPerception(), supervisor=_AlwaysOK(),
        config=OrchestratorConfig(track="A"),
    )
    result = orch.handle("slam it")
    assert result.refused is True
    assert "speed" in (result.error or "")
    assert live_mock_server.move_log == []  # never left the orchestrator
