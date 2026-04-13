#!/usr/bin/env bash
# Quantize the downloaded Gemma-4 E2B Q8_0 GGUF to Q4_K_M for tighter RAM fit.
# Requires llama.cpp build to have completed.
set -euo pipefail
LLAMA_DIR=/home/orin/work/fr5-vlm-cobot/vendor/llama.cpp
MODELS_DIR=/home/orin/work/fr5-vlm-cobot/models/gemma-4-E2B-it-GGUF
SRC="$MODELS_DIR/gemma-4-e2b-it-Q8_0.gguf"
DST="$MODELS_DIR/gemma-4-e2b-it-Q4_K_M.gguf"
BIN="$LLAMA_DIR/build/bin/llama-quantize"
[ -x "$BIN" ] || { echo "ERROR: $BIN not built yet"; exit 1; }
[ -f "$SRC" ] || { echo "ERROR: $SRC missing"; exit 1; }
echo "quantizing $SRC -> $DST (Q4_K_M)"
"$BIN" "$SRC" "$DST" Q4_K_M
ls -lh "$DST"
