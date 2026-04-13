"""Object detector abstraction + a simple OpenCV-based dev detector.

Provides a clean interface `ObjectDetector` that perception consumers depend on.
Three implementations are planned:

1. `SimpleCocoDetector` — YOLOv8 via ultralytics (CPU-ok, GPU preferred). This
   file contains only the plumbing; the weights file path is loaded at construct
   time. For a truly dependency-free dev path we also provide
   `ColorHeuristicDetector` that finds blue/green objects and credit cards.

2. `TrtYoloDetector` — TensorRT engine built from YOLOv8 ONNX (Track B).

3. `GemmaVisionDetector` — Gemma-4 E2B multimodal for open-vocabulary queries.
   Slower, lower spatial precision; used as a fallback when `SimpleCocoDetector`
   returns no hits for a requested label.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Any, Protocol

logger = logging.getLogger(__name__)


@dataclass(slots=True)
class DetectedObject:
    label: str
    confidence: float
    bbox_xyxy: tuple[int, int, int, int]  # pixel coordinates
    center_xy: tuple[int, int]
    mask: object | None = None  # numpy array if segmentation available


class ObjectDetector(Protocol):
    def detect(self, rgb_bgr: Any) -> list[DetectedObject]: ...


class SimpleCocoDetector:
    """YOLOv8 via `ultralytics`. COCO vocabulary covers bottle, cup, book, etc."""

    def __init__(self, weights: str = "yolov8n-seg.pt", conf_thresh: float = 0.25) -> None:
        self.weights = weights
        self.conf_thresh = conf_thresh
        self._model = None  # lazy load

    def _ensure_model(self) -> None:
        if self._model is None:
            from ultralytics import YOLO  # deferred import — heavy

            logger.info("loading YOLO weights: %s", self.weights)
            self._model = YOLO(self.weights)

    def detect(self, rgb_bgr: Any) -> list[DetectedObject]:
        self._ensure_model()
        assert self._model is not None
        results = self._model.predict(rgb_bgr, conf=self.conf_thresh, verbose=False)
        out: list[DetectedObject] = []
        for r in results:
            for i, box in enumerate(r.boxes.xyxy):
                x1, y1, x2, y2 = [int(v) for v in box.tolist()]
                label = r.names[int(r.boxes.cls[i])]
                conf = float(r.boxes.conf[i])
                cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                out.append(
                    DetectedObject(
                        label=label,
                        confidence=conf,
                        bbox_xyxy=(x1, y1, x2, y2),
                        center_xy=(cx, cy),
                    )
                )
        return out


class ColorHeuristicDetector:
    """Zero-dependency fallback used before YOLO weights are available.

    Finds bright-saturated blobs in HSV and labels them as generic 'object'.
    Good enough to exercise the full pipeline without downloading model weights.
    """

    def __init__(self, min_area: int = 500) -> None:
        self.min_area = min_area

    def detect(self, rgb_bgr: Any) -> list[DetectedObject]:
        import cv2
        import numpy as np

        hsv = cv2.cvtColor(rgb_bgr, cv2.COLOR_BGR2HSV)
        sat = hsv[:, :, 1]
        _, mask = cv2.threshold(sat, 120, 255, cv2.THRESH_BINARY)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out: list[DetectedObject] = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            out.append(
                DetectedObject(
                    label="object",
                    confidence=float(min(1.0, area / 5000.0)),
                    bbox_xyxy=(x, y, x + w, y + h),
                    center_xy=(x + w // 2, y + h // 2),
                )
            )
        return out
