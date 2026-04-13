#!/usr/bin/env bash
# Start the chat UI as a proper detached daemon and PID-trace it.
set -u
cd /home/orin/work/fr5-vlm-cobot
rm -rf services/ui/__pycache__
pkill -9 -f "services.ui" >/dev/null 2>&1 || true
sleep 0.5
export PYTHONPATH=/home/orin/work/fr5-vlm-cobot
export ORCHESTRATOR_URL=${ORCHESTRATOR_URL:-http://127.0.0.1:9000}
export UI_PORT=${UI_PORT:-8080}
# true double-fork daemonize
setsid bash -c "exec python3 -u -m services.ui >>/tmp/ui.log 2>&1 </dev/null" &
disown
sleep 2
if ss -tlnp 2>/dev/null | grep -q ":${UI_PORT}"; then
  echo "UI listening on :${UI_PORT}"
else
  echo "UI failed to start — last lines:"
  tail -20 /tmp/ui.log
  exit 1
fi
