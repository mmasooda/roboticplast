#!/usr/bin/env bash
# Poll the camera every 1.5 s and report any credit-card detection candidates.
# Saves the latest annotated frame to /tmp/calib/latest.jpg for browser viewing.
set -u
mkdir -p /tmp/calib
while true; do
  curl -s http://127.0.0.1:8090/snapshot.jpg -o /tmp/calib/frame.jpg 2>/dev/null || { sleep 1; continue; }
  PYTHONPATH=/home/orin/work/fr5-vlm-cobot python3 - <<'PY' 2>/dev/null
import cv2, time
from services.calibration.card_detector import detect_card_candidates, annotate
img = cv2.imread('/tmp/calib/frame.jpg')
if img is None:
    print(f"{time.strftime('%H:%M:%S')} | frame read failed", flush=True)
else:
    cands = detect_card_candidates(img)
    if not cands:
        print(f"{time.strftime('%H:%M:%S')} | no quad matches card aspect yet", flush=True)
    else:
        top = cands[0]
        print(f"{time.strftime('%H:%M:%S')} | BEST score={top.score:.2f} aspect={top.aspect_found:.3f} area={top.contour_area_px:.0f}px  ({len(cands)} candidates total)", flush=True)
    vis = annotate(img, cands[0] if cands else None)
    cv2.imwrite('/tmp/calib/latest.jpg', vis)
PY
  sleep 1.5
done
