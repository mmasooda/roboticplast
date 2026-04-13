"""Credit card corner detector — OpenCV contour path.

ISO/IEC 7810 ID-1 card: 85.60 × 53.98 mm. Aspect ratio 1.586.

Detection strategy:
  1. Grayscale + bilateral filter (preserves edges, kills texture noise).
  2. Adaptive threshold + Canny edges.
  3. findContours + approxPolyDP for 4-vertex polygons.
  4. Filter by:
     - area in plausible range for a card at 30-120 cm distance
     - aspect ratio within ±15% of 1.586
     - convexity
  5. Pick highest-scored candidate (area + aspect match).

Returns 4 corners ordered clockwise starting from the corner closest to image top-left.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

CARD_LONG_MM = 85.60
CARD_SHORT_MM = 53.98
CARD_ASPECT = CARD_LONG_MM / CARD_SHORT_MM  # 1.5857


@dataclass(slots=True)
class CardDetection:
    """Ordered corners in pixels (clockwise from TL), plus score."""

    corners_px: np.ndarray  # shape (4, 2), dtype float32
    score: float
    contour_area_px: float
    aspect_found: float


def _order_corners_cw(pts: np.ndarray) -> np.ndarray:
    """Sort 4 points clockwise starting from top-left."""
    pts = pts.reshape(-1, 2).astype(np.float32)
    s = pts.sum(axis=1)
    diff = np.diff(pts, axis=1).flatten()
    tl = pts[np.argmin(s)]
    br = pts[np.argmax(s)]
    tr = pts[np.argmin(diff)]
    bl = pts[np.argmax(diff)]
    return np.array([tl, tr, br, bl], dtype=np.float32)


def detect_card_candidates(
    image_bgr: np.ndarray,
    *,
    min_area_px: int = 800,
    max_area_px: int = 500_000,
    aspect_tolerance: float = 0.35,
    approx_eps_factor: float = 0.02,
) -> list[CardDetection]:
    """Return ALL plausible candidates (scored), not just the best — for diagnostics."""
    if image_bgr is None or image_bgr.size == 0:
        return []
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    gray = cv2.bilateralFilter(gray, 9, 75, 75)
    # Try multiple edge strategies — different cards have different edge contrasts.
    edges_canny = cv2.Canny(gray, 30, 120)
    edges_canny = cv2.dilate(edges_canny, np.ones((3, 3), np.uint8), iterations=1)
    # Adaptive threshold catches cards with low edge contrast.
    thresh = cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, 11, 2
    )
    edges = cv2.bitwise_or(edges_canny, thresh)

    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    candidates: list[CardDetection] = []
    for c in contours:
        area = float(cv2.contourArea(c))
        if area < min_area_px or area > max_area_px:
            continue
        peri = cv2.arcLength(c, closed=True)
        approx = cv2.approxPolyDP(c, approx_eps_factor * peri, closed=True)
        if len(approx) != 4 or not cv2.isContourConvex(approx):
            continue
        pts = _order_corners_cw(approx)
        w = float(np.linalg.norm(pts[0] - pts[1]))
        h = float(np.linalg.norm(pts[1] - pts[2]))
        long, short = (w, h) if w >= h else (h, w)
        if short < 1e-6:
            continue
        aspect = long / short
        aspect_err = abs(aspect - CARD_ASPECT) / CARD_ASPECT
        if aspect_err > aspect_tolerance:
            continue
        score = (1.0 - aspect_err) * (1.0 + min(area / 50_000.0, 1.0))
        candidates.append(CardDetection(
            corners_px=pts, score=float(score),
            contour_area_px=area, aspect_found=float(aspect),
        ))
    candidates.sort(key=lambda d: d.score, reverse=True)
    return candidates


def detect_card(
    image_bgr: np.ndarray,
    *,
    min_area_px: int = 2000,
    max_area_px: int = 250_000,
    aspect_tolerance: float = 0.20,
) -> CardDetection | None:
    """Find the best credit-card-shaped quadrilateral. None if nothing plausible."""
    cands = detect_card_candidates(
        image_bgr, min_area_px=min_area_px, max_area_px=max_area_px,
        aspect_tolerance=aspect_tolerance,
    )
    return cands[0] if cands else None


def annotate(image_bgr: np.ndarray, det: CardDetection | None) -> np.ndarray:
    """Draw detected corners + bbox for visual verification."""
    vis = image_bgr.copy()
    if det is None:
        cv2.putText(vis, "no card detected", (20, 40), cv2.FONT_HERSHEY_SIMPLEX,
                    0.9, (0, 0, 255), 2)
        return vis
    pts = det.corners_px.astype(int)
    cv2.polylines(vis, [pts], isClosed=True, color=(0, 255, 0), thickness=3)
    labels = ["TL", "TR", "BR", "BL"]
    for i, (x, y) in enumerate(pts):
        cv2.circle(vis, (int(x), int(y)), 6, (0, 255, 255), -1)
        cv2.putText(vis, labels[i], (int(x) + 8, int(y) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    cv2.putText(
        vis,
        f"card aspect={det.aspect_found:.3f} (ideal 1.586), area={det.contour_area_px:.0f}px, score={det.score:.2f}",
        (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2,
    )
    return vis
