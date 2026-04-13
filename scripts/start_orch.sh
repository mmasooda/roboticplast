#!/usr/bin/env bash
set -u
cd /home/orin/work/fr5-vlm-cobot
rm -rf services/orchestrator/__pycache__ services/fairino_client/__pycache__
pkill -9 -f "services.orchestrator" >/dev/null 2>&1 || true
sleep 0.5
export PYTHONPATH=/home/orin/work/fr5-vlm-cobot
export LLM_URL=${LLM_URL:-http://127.0.0.1:8081}
export CAMERA_URL=${CAMERA_URL:-http://127.0.0.1:8090}
export FR5_USE_MOCK=${FR5_USE_MOCK:-0}
export FR5_IP=${FR5_IP:-192.168.58.2}
export TRACK=${TRACK:-A}
setsid bash -c "exec python3 -u -m services.orchestrator >>/tmp/orch.log 2>&1 </dev/null" &
disown
sleep 3
if ss -tlnp 2>/dev/null | grep -q ":9000"; then
  echo "orch listening on :9000  (FR5=${FR5_IP}, MOCK=${FR5_USE_MOCK})"
else
  echo "orch failed to start — last lines:"
  tail -30 /tmp/orch.log
  exit 1
fi
