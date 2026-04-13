"""Orchestrator core — converts chat turns into supervised tool dispatches.

No ROS 2 imports here so this file is unit-testable with no hardware.
The ROS 2 adapter (``orchestrator_node.py``) wires topics, services, and the
supervisor veto onto this core logic.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field
from typing import Any, Protocol

from .llm_client import LLMClient, ToolCall

logger = logging.getLogger(__name__)


class SupervisorGate(Protocol):
    def motion_enabled(self) -> bool: ...
    def reason(self) -> str: ...


class MotionBackend(Protocol):
    def move_object(
        self,
        object_name: str,
        dx_m: float,
        dy_m: float,
        dz_m: float,
        speed_m_s: float,
    ) -> dict[str, Any]: ...

    def abort(self) -> dict[str, Any]: ...

    def set_spray(self, on: bool) -> dict[str, Any]: ...

    def set_lift_height(self, height_m: float) -> dict[str, Any]: ...


class PerceptionBackend(Protocol):
    def locate_object(self, name: str) -> list[dict[str, Any]]: ...
    def describe_scene(self) -> str: ...


@dataclass
class OrchestratorConfig:
    track: str = "A"  # "A" or "B"
    max_displacement_m: float = 0.30
    track_a_max_speed_m_s: float = 0.15  # raised for demo; operator has e-stop
    track_b_max_speed_m_s: float = 0.15
    conversation_history_turns: int = 8


@dataclass
class TurnResult:
    tool_call: ToolCall | None = None
    tool_result: dict[str, Any] | None = None
    error: str | None = None
    refused: bool = False
    history_delta: list[dict[str, Any]] = field(default_factory=list)


class Orchestrator:
    """One-turn-at-a-time dispatcher with supervisor veto and argument clamping."""

    def __init__(
        self,
        llm: LLMClient,
        motion: MotionBackend,
        perception: PerceptionBackend,
        supervisor: SupervisorGate,
        config: OrchestratorConfig | None = None,
    ) -> None:
        self.llm = llm
        self.motion = motion
        self.perception = perception
        self.supervisor = supervisor
        self.config = config or OrchestratorConfig()
        self._history: list[dict[str, Any]] = []

    # ---------------------------------------------------------------- main
    def handle(self, user_text: str, image_jpeg: bytes | None = None) -> TurnResult:
        text = user_text.strip()
        if not text:
            return TurnResult(error="empty input")

        # Emergency-word short circuit — does not go to the LLM.
        if text.lower() in {"stop", "halt", "abort", "emergency"}:
            result = self.motion.abort()
            return TurnResult(
                tool_call=ToolCall(name="abort", arguments={}),
                tool_result=result,
            )

        try:
            call = self.llm.complete_tool_call(
                text, image_jpeg=image_jpeg, history=self._history[-self.config.conversation_history_turns :]
            )
        except Exception as exc:  # noqa: BLE001 — exposed as error back to the user
            logger.exception("LLM call failed")
            return TurnResult(error=f"llm: {exc}")

        clamped = self._clamp_arguments(call)
        if clamped.refused:
            self._remember_turn(text, clamped)
            return clamped

        gated = self._enforce_supervisor(clamped.tool_call)
        if gated.refused:
            self._remember_turn(text, gated)
            return gated

        dispatched = self._dispatch(gated.tool_call)
        self._remember_turn(text, dispatched)
        return dispatched

    # ---------------------------------------------------------------- clamp
    def _clamp_arguments(self, call: ToolCall) -> TurnResult:
        if call.name == "move_object":
            try:
                for key in ("dx_m", "dy_m", "dz_m"):
                    v = float(call.arguments.get(key, 0.0))
                    if abs(v) > self.config.max_displacement_m:
                        return TurnResult(
                            tool_call=call,
                            refused=True,
                            error=f"{key}={v:.3f}m exceeds max {self.config.max_displacement_m:.3f}m",
                        )
                    call.arguments[key] = v

                speed = float(call.arguments.get("speed_m_s", 0.0))
                cap = (
                    self.config.track_a_max_speed_m_s
                    if self.config.track == "A"
                    else self.config.track_b_max_speed_m_s
                )
                if speed <= 0.0 or speed > cap:
                    return TurnResult(
                        tool_call=call,
                        refused=True,
                        error=f"speed {speed:.3f}m/s outside (0, {cap:.3f}]",
                    )
                call.arguments["speed_m_s"] = speed
            except (TypeError, ValueError) as exc:
                return TurnResult(tool_call=call, refused=True, error=f"bad arguments: {exc}")

        if call.name == "set_lift_height":
            try:
                h = float(call.arguments.get("height_m", 0.0))
                if not 0.0 <= h <= 3.5:
                    return TurnResult(
                        tool_call=call, refused=True, error=f"height {h:.2f} outside [0, 3.5]"
                    )
                call.arguments["height_m"] = h
            except (TypeError, ValueError) as exc:
                return TurnResult(tool_call=call, refused=True, error=f"bad arguments: {exc}")

        if call.name in {"set_spray", "set_lift_height"} and self.config.track == "A":
            return TurnResult(tool_call=call, refused=True, error=f"{call.name} not allowed in Track A")

        return TurnResult(tool_call=call)

    # ---------------------------------------------------------------- supervisor
    def _enforce_supervisor(self, call: ToolCall) -> TurnResult:
        if call.name in {"move_object", "set_spray", "set_lift_height"}:
            if not self.supervisor.motion_enabled():
                return TurnResult(
                    tool_call=call,
                    refused=True,
                    error=f"supervisor veto: {self.supervisor.reason()}",
                )
        return TurnResult(tool_call=call)

    # ---------------------------------------------------------------- dispatch
    def _dispatch(self, call: ToolCall) -> TurnResult:
        try:
            if call.name == "locate_object":
                result = {"hits": self.perception.locate_object(str(call.arguments.get("name", "")))}
            elif call.name == "describe_scene":
                result = {"description": self.perception.describe_scene()}
            elif call.name == "move_object":
                result = self.motion.move_object(
                    object_name=str(call.arguments["object_name"]),
                    dx_m=float(call.arguments["dx_m"]),
                    dy_m=float(call.arguments["dy_m"]),
                    dz_m=float(call.arguments["dz_m"]),
                    speed_m_s=float(call.arguments["speed_m_s"]),
                )
            elif call.name == "set_spray":
                result = self.motion.set_spray(on=bool(call.arguments.get("on", False)))
            elif call.name == "set_lift_height":
                result = self.motion.set_lift_height(height_m=float(call.arguments["height_m"]))
            elif call.name == "abort":
                result = self.motion.abort()
            elif call.name == "ask_operator":
                result = {"question": str(call.arguments.get("question", ""))}
            else:
                return TurnResult(tool_call=call, error=f"unknown tool {call.name!r}")
        except Exception as exc:  # noqa: BLE001
            logger.exception("dispatch failed")
            return TurnResult(tool_call=call, error=f"dispatch failed: {exc}")

        return TurnResult(tool_call=call, tool_result=result)

    # ---------------------------------------------------------------- memory
    def _remember_turn(self, user_text: str, turn: TurnResult) -> None:
        self._history.append({"role": "user", "content": user_text})
        if turn.tool_call is not None:
            self._history.append(
                {
                    "role": "assistant",
                    "content": f'{{"tool": "{turn.tool_call.name}", "arguments": {turn.tool_call.arguments!r}}}',
                }
            )
        if turn.tool_result is not None:
            self._history.append({"role": "tool", "content": str(turn.tool_result)})

    @property
    def history(self) -> list[dict[str, Any]]:
        return list(self._history)
