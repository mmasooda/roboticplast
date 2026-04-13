"""Unit tests for the orchestrator core — mocked LLM/motion/perception/supervisor."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any
from unittest.mock import MagicMock

import pytest

from services.orchestrator.llm_client import ToolCall
from services.orchestrator.orchestrator import (
    MotionBackend,
    Orchestrator,
    OrchestratorConfig,
    PerceptionBackend,
    SupervisorGate,
)


class _Gate:
    def __init__(self, enabled: bool = True, reason: str = "") -> None:
        self._enabled = enabled
        self._reason = reason

    def motion_enabled(self) -> bool:
        return self._enabled

    def reason(self) -> str:
        return self._reason


@dataclass
class _Motion:
    moves: list[dict[str, Any]] = field(default_factory=list)
    aborts: int = 0

    def move_object(
        self,
        object_name: str,
        dx_m: float,
        dy_m: float,
        dz_m: float,
        speed_m_s: float,
    ) -> dict[str, Any]:
        self.moves.append(
            {
                "object_name": object_name,
                "dx_m": dx_m,
                "dy_m": dy_m,
                "dz_m": dz_m,
                "speed_m_s": speed_m_s,
            }
        )
        return {"status": "dispatched"}

    def abort(self) -> dict[str, Any]:
        self.aborts += 1
        return {"status": "aborted"}

    def set_spray(self, on: bool) -> dict[str, Any]:
        return {"spray": on}

    def set_lift_height(self, height_m: float) -> dict[str, Any]:
        return {"height_m": height_m}


@dataclass
class _Perception:
    hits: list[dict[str, Any]] = field(default_factory=list)

    def locate_object(self, name: str) -> list[dict[str, Any]]:
        return [
            {**h, "queried_name": name} for h in self.hits if h.get("label", "").lower() == name.lower()
        ]

    def describe_scene(self) -> str:
        return "a tabletop with a water bottle, a credit card, and a coffee cup"


def _llm_returning(call: ToolCall) -> MagicMock:
    llm = MagicMock()
    llm.complete_tool_call = MagicMock(return_value=call)
    return llm


def _make(
    *,
    llm: Any,
    supervisor_enabled: bool = True,
    supervisor_reason: str = "",
    track: str = "A",
) -> tuple[Orchestrator, _Motion, _Perception, _Gate]:
    motion = _Motion()
    perception = _Perception(
        hits=[
            {
                "label": "water bottle",
                "confidence": 0.92,
                "pose_base_link": [0.4, 0.0, 0.25],
            }
        ]
    )
    gate = _Gate(enabled=supervisor_enabled, reason=supervisor_reason)
    orch = Orchestrator(
        llm=llm, motion=motion, perception=perception, supervisor=gate,
        config=OrchestratorConfig(track=track),
    )
    return orch, motion, perception, gate


@pytest.mark.unit
def test_stop_word_shortcircuits_to_abort() -> None:
    llm = _llm_returning(ToolCall("locate_object", {"name": "bottle"}))  # not called
    orch, motion, _, _ = _make(llm=llm)
    res = orch.handle("STOP")
    assert motion.aborts == 1
    assert res.tool_call is not None and res.tool_call.name == "abort"
    llm.complete_tool_call.assert_not_called()


@pytest.mark.unit
def test_move_object_happy_path() -> None:
    llm = _llm_returning(
        ToolCall("move_object", {
            "object_name": "water bottle", "dx_m": 0.10, "dy_m": 0.0, "dz_m": 0.0, "speed_m_s": 0.03,
        })
    )
    orch, motion, _, _ = _make(llm=llm)
    res = orch.handle("move the water bottle 10 cm right at 3 cm/s")
    assert res.error is None
    assert res.tool_result == {"status": "dispatched"}
    assert len(motion.moves) == 1
    assert motion.moves[0]["dx_m"] == 0.10


@pytest.mark.unit
def test_move_object_speed_exceeds_cap_refused() -> None:
    llm = _llm_returning(
        ToolCall("move_object", {
            "object_name": "bottle", "dx_m": 0.1, "dy_m": 0.0, "dz_m": 0.0, "speed_m_s": 0.50,
        })
    )
    orch, motion, _, _ = _make(llm=llm)
    res = orch.handle("zoom it")
    assert res.refused
    assert "speed" in (res.error or "")
    assert motion.moves == []


@pytest.mark.unit
def test_move_object_dx_exceeds_cap_refused() -> None:
    llm = _llm_returning(
        ToolCall("move_object", {
            "object_name": "bottle", "dx_m": 1.0, "dy_m": 0.0, "dz_m": 0.0, "speed_m_s": 0.03,
        })
    )
    orch, motion, _, _ = _make(llm=llm)
    res = orch.handle("yeet it")
    assert res.refused
    assert "dx_m" in (res.error or "")


@pytest.mark.unit
def test_supervisor_veto_blocks_motion() -> None:
    llm = _llm_returning(
        ToolCall("move_object", {
            "object_name": "bottle", "dx_m": 0.05, "dy_m": 0.0, "dz_m": 0.0, "speed_m_s": 0.02,
        })
    )
    orch, motion, _, _ = _make(llm=llm, supervisor_enabled=False, supervisor_reason="joint_state_stale")
    res = orch.handle("nudge it")
    assert res.refused
    assert "supervisor veto" in (res.error or "")
    assert "joint_state_stale" in (res.error or "")
    assert motion.moves == []


@pytest.mark.unit
def test_locate_object_returns_perception_hits() -> None:
    llm = _llm_returning(ToolCall("locate_object", {"name": "water bottle"}))
    orch, _, _, _ = _make(llm=llm)
    res = orch.handle("where is the water bottle")
    assert res.error is None
    assert res.tool_result is not None
    hits = res.tool_result["hits"]
    assert len(hits) == 1
    assert hits[0]["label"] == "water bottle"


@pytest.mark.unit
def test_track_a_rejects_set_spray() -> None:
    llm = _llm_returning(ToolCall("set_spray", {"on": True}))
    orch, _, _, _ = _make(llm=llm, track="A")
    res = orch.handle("spray")
    assert res.refused
    assert "Track A" in (res.error or "")


@pytest.mark.unit
def test_track_b_allows_set_spray_when_supervisor_ok() -> None:
    llm = _llm_returning(ToolCall("set_spray", {"on": True}))
    orch, _, _, _ = _make(llm=llm, track="B")
    res = orch.handle("spray")
    assert res.error is None
    assert res.tool_result == {"spray": True}


@pytest.mark.unit
def test_history_accumulates_across_turns() -> None:
    llm = MagicMock()
    llm.complete_tool_call = MagicMock(
        side_effect=[
            ToolCall("describe_scene", {}),
            ToolCall("locate_object", {"name": "water bottle"}),
        ]
    )
    orch, _, _, _ = _make(llm=llm)
    orch.handle("what do you see")
    orch.handle("where is the water bottle")
    history = orch.history
    assert len(history) >= 4  # 2 users + 2 assistants + maybe tool messages
    assert history[0]["role"] == "user"
