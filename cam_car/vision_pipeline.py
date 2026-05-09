"""
vision_pipeline.py
──────────────────
All OpenCV logic for the distributed IoT bot.

Key innovation — DUAL-HEMISPHERE obstacle detection:
  The forward view is split into LEFT and RIGHT halves.
  Each is independently checked for obstacles.
  This tells navigation which side is clear for the detour
  (e.g. obstacle on the right → detour left).

Returns a VisionResult dataclass each frame.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field
from typing import Optional, Tuple

import cv2
import numpy as np

import config

logger = logging.getLogger(__name__)


# ── Data types ────────────────────────────────────────────────

@dataclass
class PathInfo:
    detected:   bool  = False
    centroid_x: int   = 0
    centroid_y: int   = 0
    error:      float = 0.0   # −1.0 (hard left) … 0.0 (centred) … +1.0 (hard right)
    area:       int   = 0


@dataclass
class HemisphereInfo:
    """Obstacle state for one half of the forward view."""
    obstacle:   bool  = False
    area_ratio: float = 0.0   # fraction of hemisphere area


@dataclass
class ObstacleInfo:
    left:     HemisphereInfo = field(default_factory=HemisphereInfo)
    right:    HemisphereInfo = field(default_factory=HemisphereInfo)

    @property
    def any_obstacle(self) -> bool:
        return self.left.obstacle or self.right.obstacle

    @property
    def clear_side(self) -> str:
        """'left' | 'right' | 'none' — which side has more room."""
        if not self.any_obstacle:
            return "none"
        if self.left.obstacle and not self.right.obstacle:
            return "right"
        if self.right.obstacle and not self.left.obstacle:
            return "left"
        # Both blocked — pick the side with the smaller obstacle
        if self.left.area_ratio <= self.right.area_ratio:
            return "left"
        return "right"


@dataclass
class VisionResult:
    path:        PathInfo    = field(default_factory=PathInfo)
    obstacle:    ObstacleInfo = field(default_factory=ObstacleInfo)
    debug_frame: Optional[np.ndarray] = field(default=None, repr=False)


# ── Pipeline ──────────────────────────────────────────────────

class VisionPipeline:
    """Per-frame vision processor. Stateless (no inter-frame memory)."""

    def __init__(self) -> None:
        self._path_lo = np.array(config.PATH_HSV_LOWER)
        self._path_hi = np.array(config.PATH_HSV_UPPER)
        self._obs_lo  = np.array(config.OBS_HSV_LOWER)
        self._obs_hi  = np.array(config.OBS_HSV_UPPER)

        kern_open  = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        kern_close = cv2.getStructuringElement(cv2.MORPH_RECT, (15, 15))
        self._open  = kern_open
        self._close = kern_close

    def process(self, frame: np.ndarray, draw_debug: bool = True) -> VisionResult:
        h, w = frame.shape[:2]
        result = VisionResult()
        hsv    = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # ── Path detection (bottom ROI) ───────────────────────
        roi_top = int(h * config.ROI_TOP_FRACTION)
        path_roi = hsv[roi_top:h, :]
        path_mask = self._mask(path_roi, self._path_lo, self._path_hi)
        result.path = self._detect_path(path_mask, roi_top, w, h)

        # ── Dual-hemisphere obstacle detection ────────────────
        cy1 = int(h * config.OBS_Y_FRACTION[0])
        cy2 = int(h * config.OBS_Y_FRACTION[1])
        mid  = w // 2

        left_roi  = hsv[cy1:cy2, 0:mid]
        right_roi = hsv[cy1:cy2, mid:w]

        left_mask  = self._mask(left_roi,  self._obs_lo, self._obs_hi)
        right_mask = self._mask(right_roi, self._obs_lo, self._obs_hi)

        hem_area = (cy2 - cy1) * mid
        result.obstacle.left  = self._detect_hemisphere(left_mask,  hem_area)
        result.obstacle.right = self._detect_hemisphere(right_mask, hem_area)

        if result.obstacle.any_obstacle:
            logger.debug(
                "Obstacle — L:%.2f%% R:%.2f%% → clear=%s",
                result.obstacle.left.area_ratio * 100,
                result.obstacle.right.area_ratio * 100,
                result.obstacle.clear_side,
            )

        # ── Debug overlay ─────────────────────────────────────
        if draw_debug:
            result.debug_frame = self._annotate(
                frame.copy(), result, roi_top, cy1, cy2, mid, w, h
            )

        return result

    # ── Internal helpers ─────────────────────────────────────

    def _mask(self, hsv_roi, lo, hi) -> np.ndarray:
        m = cv2.inRange(hsv_roi, lo, hi)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN,  self._open)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, self._close)
        return m

    def _detect_path(self, mask, roi_top, w, h) -> PathInfo:
        info = PathInfo()
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return info
        largest = max(contours, key=cv2.contourArea)
        area    = cv2.contourArea(largest)
        if area < config.PATH_MIN_AREA:
            return info
        M = cv2.moments(largest)
        if M["m00"] == 0:
            return info
        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"]) + roi_top
        error = (cx - w / 2) / (w / 2)
        info.detected   = True
        info.centroid_x = cx
        info.centroid_y = cy
        info.area       = int(area)
        info.error      = float(error)
        return info

    @staticmethod
    def _detect_hemisphere(mask, hem_area: int) -> HemisphereInfo:
        info = HemisphereInfo()
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return info
        total = sum(cv2.contourArea(c) for c in contours)
        ratio = total / (hem_area + 1e-6)
        info.area_ratio = float(ratio)
        info.obstacle   = ratio >= config.OBS_AREA_RATIO
        return info

    @staticmethod
    def _annotate(frame, result: VisionResult,
                  roi_top, cy1, cy2, mid, w, h) -> np.ndarray:
        # ROI divider
        cv2.line(frame, (0, roi_top), (w, roi_top), (200, 200, 0), 1)
        # Hemisphere divider
        cv2.line(frame, (mid, cy1), (mid, cy2), (200, 200, 200), 1)
        # Hemisphere boxes
        lc = (0, 0, 255) if result.obstacle.left.obstacle  else (0, 200, 0)
        rc = (0, 0, 255) if result.obstacle.right.obstacle else (0, 200, 0)
        cv2.rectangle(frame, (0, cy1),   (mid, cy2), lc, 1)
        cv2.rectangle(frame, (mid, cy1), (w,   cy2), rc, 1)
        cv2.putText(frame, f"L {result.obstacle.left.area_ratio:.2%}",
                    (8, cy1 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, lc, 1)
        cv2.putText(frame, f"R {result.obstacle.right.area_ratio:.2%}",
                    (mid + 8, cy1 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, rc, 1)
        # Path centroid
        if result.path.detected:
            px, py = result.path.centroid_x, result.path.centroid_y
            cv2.circle(frame, (px, py), 8, (0, 255, 0), -1)
            cv2.line(frame, (w // 2, h - 10), (px, py), (0, 255, 0), 2)
        # Centre line
        cv2.line(frame, (w // 2, roi_top), (w // 2, h), (255, 255, 0), 1)
        # HUD
        err = f"err {result.path.error:+.3f}" if result.path.detected else "PATH LOST"
        cv2.putText(frame, err, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)
        if result.obstacle.any_obstacle:
            cs = result.obstacle.clear_side.upper()
            cv2.putText(frame, f"OBS  clear={cs}", (8, 36),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 80, 255), 1)
        return frame
