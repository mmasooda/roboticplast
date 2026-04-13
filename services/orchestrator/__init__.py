"""Orchestrator — glue between chat UI, LLM, perception, and motion.

The orchestrator is the ONLY component that invokes the LLM. It converts
natural-language commands into structured tool calls, dispatches them through
the safety supervisor, and reports results back to the chat UI.
"""

from .llm_client import LLMClient, ToolCall
from .orchestrator import Orchestrator, OrchestratorConfig

__all__ = ["LLMClient", "Orchestrator", "OrchestratorConfig", "ToolCall"]
