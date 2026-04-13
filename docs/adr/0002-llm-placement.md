# ADR-0002: LLM placement — Gemma-4 E2B-it, in-loop for Track A, out-of-loop for Track B

- **Status:** accepted
- **Date:** 2026-04-12
- **Deciders:** E2, E3, Judge
- **Context tags:** `track-A`, `track-B`, `safety`, `llm`, `perception`

## Context

The operator asked for Gemma-4 as the chat interface. Verified: `google/gemma-4-E2B-it` (multimodal text+image+audio+video, 5.1 B total params, 2.3 B effective via per-layer embeddings, 128 K context) was released March 2026. Google's own reference memory footprint is ≈3.2 GB for E2B weights at Q4_0; with KV cache and vision encoder activations, realistic runtime footprint is ≈4–5 GB on Jetson Orin Nano 8 GB. This is tight but feasible with discipline (CLI-only session, long-lived service, capped context window, ZRAM).

Ollama does not yet support Gemma-4 multimodal reliably (new architecture). `llama.cpp` upstream supports Gemma-4 (E-variants included) once the appropriate GGUF conversion lands; community GGUFs are available.

For Track A (lab teleop, non-contact), the LLM's latency and error modes are tolerable because there is a human supervisor present, a 5 cm/s velocity cap, and a strict workspace box. The LLM emits **structured tool calls** with clamped numeric parameters; it does not emit trajectories.

For Track B (wall spraying), the LLM's failure modes are not tolerable in the motion loop. Vision hallucinations or tool-call errors during a spray pass can cause material waste, surface damage, or collision. Contact and near-contact motion must be deterministic.

## Options

1. LLM drives motion in both tracks (Gemini-style suggestion). **Rejected** — unsafe for Track B.
2. No LLM anywhere until Track B hardware is upgraded. **Rejected** — blocks today's Track A work, and underuses Gemma as a useful operator-facing tool.
3. LLM in-loop for Track A with structured tool calling + supervisor veto; LLM operator-facing only for Track B (parameters, reports, explanation, not trajectories). **Accepted.**

## Decision

- Track A: Gemma-4 E2B-it, Q4_K_M GGUF, served via `llama.cpp-server` on Jetson with OpenAI-compatible API. Orchestrator calls tools `locate_object`, `describe_scene`, `move_object`, `abort`. The supervisor node has a hard veto on every motion request, regardless of what the LLM emitted.
- Track B: same LLM service, but restricted to operator-facing roles: set planner parameters ("overlap 20 %, speed 5 cm/s"), generate reports, explain skipped regions. No direct motion tool calls. Spray pass is produced by a deterministic coverage planner.
- Detector pairing: Gemma-4 can reason over images, but Ultralytics-quality bounding boxes from YOLOv8-seg (or OWLv2 for open-vocabulary construction classes) are better for pose extraction. Detector runs in a TensorRT/NITROS graph; Gemma consumes detections + the live frame to decide intent.

## Consequences

- Positive:
  - Clear contract: LLM proposes; supervisor disposes.
  - Track A ships with a usable natural-language interface.
  - Track B retains determinism in the contact envelope.
- Negative:
  - Two prompt surfaces to maintain.
  - RAM budget is tight; must close the desktop session and run CLI-only for reliable Track A.
  - Quantization + multimodal support for Gemma-4 on `llama.cpp` is a moving target — pin the upstream commit.
- Follow-up:
  - `services/llm/` — Dockerfile, build script, GGUF download, server config.
  - Eval harness: 30 scripted prompts for Track A + 10 scripted Track B operator questions.
  - Pin the exact `llama.cpp` commit once tool calls are validated.
