#!/usr/bin/env bash
set -euo pipefail
: "${MODEL_PATH:?MODEL_PATH must be set}"
: "${PORT:=8081}"
: "${CONTEXT_SIZE:=8192}"
: "${GPU_LAYERS:=999}"

ARGS=(
  --host 0.0.0.0
  --port "${PORT}"
  --model "${MODEL_PATH}"
  --ctx-size "${CONTEXT_SIZE}"
  --n-gpu-layers "${GPU_LAYERS}"
  --threads 6
  --batch-size 256
  --parallel 1
  --cont-batching
  --metrics
  --chat-template gemma
)

if [ -n "${MMPROJ_PATH:-}" ] && [ -f "${MMPROJ_PATH}" ]; then
  ARGS+=( --mmproj "${MMPROJ_PATH}" )
fi

echo "[llm] starting llama-server: ${ARGS[*]}"
exec /usr/local/bin/llama-server "${ARGS[@]}"
