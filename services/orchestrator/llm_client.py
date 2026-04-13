"""LLM client — OpenAI-compatible streaming wrapper around llama.cpp-server.

Parses single-line JSON tool calls emitted by Gemma-4 E2B-it per the system
prompt. Rejects anything that is not a valid tool call. Supports vision by
inlining a base64-encoded image in the message content when mmproj is loaded.
"""

from __future__ import annotations

import base64
import json
import logging
from dataclasses import dataclass
from typing import Any

import httpx

logger = logging.getLogger(__name__)


ALLOWED_TOOLS: frozenset[str] = frozenset(
    {
        "locate_object",
        "describe_scene",
        "move_object",
        "set_spray",
        "set_lift_height",
        "abort",
        "ask_operator",
    }
)


@dataclass(slots=True)
class ToolCall:
    name: str
    arguments: dict[str, Any]

    @classmethod
    def parse(cls, raw: str) -> "ToolCall":
        """Parse a single-line JSON tool call. Raises `ValueError` on bad input."""
        try:
            obj = json.loads(raw.strip())
        except json.JSONDecodeError as exc:
            raise ValueError(f"not JSON: {raw!r}") from exc
        if not isinstance(obj, dict):
            raise ValueError(f"tool call must be object, got {type(obj).__name__}")
        name = obj.get("tool")
        args = obj.get("arguments", {})
        if not isinstance(name, str):
            raise ValueError(f"tool name missing or not a string: {obj}")
        if name not in ALLOWED_TOOLS:
            raise ValueError(f"tool {name!r} not in allow-list")
        if not isinstance(args, dict):
            raise ValueError(f"arguments must be object, got {type(args).__name__}")
        return cls(name=name, arguments=args)


class LLMClient:
    """Minimal OpenAI-compat client targeting llama.cpp-server."""

    def __init__(
        self,
        base_url: str = "http://127.0.0.1:8081",
        model: str = "gemma-4-e2b-it",
        timeout_s: float = 60.0,
        system_prompt: str = "",
    ) -> None:
        self.base_url = base_url.rstrip("/")
        self.model = model
        self.timeout_s = timeout_s
        self.system_prompt = system_prompt
        self._http = httpx.Client(timeout=timeout_s)

    def close(self) -> None:
        self._http.close()

    def _build_message_content(
        self, text: str, image_bytes: bytes | None
    ) -> list[dict[str, Any]] | str:
        if image_bytes is None:
            return text
        b64 = base64.b64encode(image_bytes).decode("ascii")
        return [
            {"type": "text", "text": text},
            {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
        ]

    def complete_tool_call(
        self,
        user_text: str,
        *,
        image_jpeg: bytes | None = None,
        history: list[dict[str, Any]] | None = None,
    ) -> ToolCall:
        """Ask the LLM to produce a tool call for `user_text`. Raises on bad output."""
        history = history or []
        messages: list[dict[str, Any]] = []
        if self.system_prompt:
            messages.append({"role": "system", "content": self.system_prompt})
        messages.extend(history)
        messages.append(
            {
                "role": "user",
                "content": self._build_message_content(user_text, image_jpeg),
            }
        )
        payload = {
            "model": self.model,
            "messages": messages,
            "temperature": 0.0,
            "max_tokens": 512,
            "stream": False,
            "chat_template_kwargs": {"enable_thinking": False},
        }
        r = self._http.post(f"{self.base_url}/v1/chat/completions", json=payload)
        r.raise_for_status()
        data = r.json()
        try:
            content = data["choices"][0]["message"]["content"]
        except (KeyError, IndexError) as exc:
            raise RuntimeError(f"unexpected LLM response shape: {data!r}") from exc
        return ToolCall.parse(content)

    def healthcheck(self) -> bool:
        try:
            r = self._http.get(f"{self.base_url}/health", timeout=2.0)
            return r.status_code == 200
        except httpx.RequestError:
            return False
