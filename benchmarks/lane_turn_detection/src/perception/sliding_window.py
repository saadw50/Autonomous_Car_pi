"""Experimental image-plane sliding windows for offline lane comparison.

This detector is deliberately separate from the live entry point. It does not
use an uncalibrated perspective transform or claim physical lane dimensions.
It shares the deployed tape mask, ROI, scene guards and bounded width tracker.
"""
from __future__ import annotations

import time
import cv2
import numpy as np

try:
    import config
except ImportError:
    from .. import config
from perception.lane import LaneDetector, LaneResult


class SlidingWindowLaneDetector(LaneDetector):
    """Trace markings from the near road toward the horizon in image pixels."""

    def __init__(self, cfg=config, clock=time.monotonic, max_near_gap=.16):
        super().__init__(cfg=cfg, clock=clock)
        if not 0 <= max_near_gap <= .30:
            raise ValueError('max_near_gap must be between 0 and .30 of image height')
        self.windows = 8
        self.margin_fraction = .10
        self.min_pixels = 18
        self.min_windows = 3
        self.max_near_gap = max_near_gap

    def _trace(self, mask, start_x, y_top, y_bottom):
        h, w = mask.shape
        ys, xs = np.nonzero(mask)
        centre = float(start_x)
        margin = max(12, int(self.margin_fraction * w))
        step = max(1, (y_bottom - y_top) / self.windows)
        selected, window_centres = [], []
        for k in range(self.windows):
            lo = int(max(y_top, y_bottom - (k + 1) * step))
            hi = int(y_bottom - k * step)
            take = (ys >= lo) & (ys < hi) & (np.abs(xs - centre) <= margin)
            if np.count_nonzero(take) >= self.min_pixels:
                x = xs[take]
                y = ys[take]
                # Median guards the path against a few bright pixels at the edge.
                centre = float(np.median(x))
                selected.append((x, y))
                window_centres.append((centre, float(np.median(y))))
        if len(selected) < self.min_windows:
            return None
        x = np.concatenate([p[0] for p in selected])
        y = np.concatenate([p[1] for p in selected])
        # Fitting one centre per window prevents wide tape from dominating.
        points = np.asarray(window_centres)
        if np.ptp(points[:, 1]) < .20 * (y_bottom - y_top):
            return None
        fit = np.polyfit(points[:, 1] / h, points[:, 0], 2)
        residual = np.sqrt(np.mean((np.polyval(fit, points[:, 1] / h) - points[:, 0]) ** 2))
        if not np.isfinite(fit).all() or residual > .04 * w:
            return None
        # A quadratic passing through a handful of glare patches can swing
        # implausibly fast. Reject extreme changes in image-plane tangent.
        y_norm = points[:, 1] / h
        slope = (2 * fit[0] * y_norm + fit[1]) / h
        if np.max(np.abs(slope)) > 1.5 or np.ptp(slope) > .75:
            return None
        # Reject fits requiring long extrapolation beyond the nearest observation.
        if y_bottom - np.max(y) > self.max_near_gap * h:
            return None
        return fit, window_centres

    def process(self, frame, frame_time=None):
        c = self.cfg
        h, w = frame.shape[:2]
        binary = self._mask_tape(frame)
        roi = np.zeros((h, w), np.uint8)
        cv2.fillPoly(roi, self._roi_poly(w, h), 255)
        mask = cv2.bitwise_and(binary, roi)
        coverage = np.count_nonzero(mask) / max(1, np.count_nonzero(roi))
        l_channel = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)[:, :, 0]
        values = l_channel[roi > 0]
        dark_ratio = float(np.median(values)) / max(1., float(np.percentile(values, 95)))
        scene_ok = coverage <= c.MAX_TAPE_COVERAGE and dark_ratio <= c.MAT_DARK_RATIO_MAX
        top, bottom = int(c.ROI_TOP_Y * h), min(h, int(c.ROI_BOTTOM_Y * h))
        # Seed from the nearer half, with one independent peak per image half.
        hist = np.count_nonzero(mask[(top + bottom) // 2:bottom, :], axis=0)
        midpoint = w // 2
        traces = []
        for start, end in ((0, midpoint), (midpoint, w)):
            section = hist[start:end]
            if not section.size or np.max(section) < 4:
                traces.append(None)
            else:
                traces.append(self._trace(mask, start + int(np.argmax(section)), top, bottom))
        y_eval = bottom - 1
        locations = [float(np.polyval(t[0], y_eval / h)) if t is not None else None for t in traces]
        # Pair geometry must remain plausible throughout the part of the ROI
        # where both paths were actually observed, not only at one row.
        if all(t is not None for t in traces):
            common_min = max(min(p[1] for p in t[1]) for t in traces)
            common_max = min(max(p[1] for p in t[1]) for t in traces)
            if common_max - common_min < .12 * (bottom - top):
                locations = [None, None]
            else:
                rows = np.linspace(common_min, common_max, 5) / h
                widths = np.polyval(traces[1][0], rows) - np.polyval(traces[0][0], rows)
                if (not np.isfinite(widths).all() or np.any(widths < .10 * w)
                        or np.any(widths > c.LANE_MODEL_MAX_WIDTH * w)):
                    locations = [None, None]
        if not scene_ok:
            locations = [None, None]
        left, right = locations
        centre, confidence, estimated, age = self._tracker.update(
            left, right, w, self._clock() if frame_time is None else frame_time,
            scene_ok=scene_ok)
        if centre is None:
            centre = self._last_center if self._last_center is not None else w / 2
        if self._last_center is not None and confidence > 0:
            centre = c.LANE_SMOOTHING * self._last_center + (1 - c.LANE_SMOOTHING) * centre
        self._last_center = centre if confidence > 0 else None
        overlay = frame.copy()
        cv2.polylines(overlay, self._roi_poly(w, h), True, (90, 140, 90), 1)
        for trace, observed, colour in zip(traces, locations, ((0, 0, 255), (255, 0, 0))):
            if trace is None or observed is None:
                continue
            rows = np.linspace(min(p[1] for p in trace[1]), max(p[1] for p in trace[1]), 50)
            x = np.polyval(trace[0], rows / h)
            points = np.column_stack((np.clip(x, 0, w - 1), rows)).astype(np.int32)
            cv2.polylines(overlay, [points], False, colour, 3)
        colour = (0, 255, 0) if confidence >= c.LANE_MIN_CONFIDENCE else (0, 0, 255)
        cv2.circle(overlay, (int(np.clip(centre, 0, w - 1)), y_eval), 7, colour, -1)
        label = 'estimated' if estimated else ('both observed' if left is not None and right is not None and confidence >= c.LANE_MIN_CONFIDENCE else 'not usable')
        cv2.putText(overlay, 'sliding: ' + label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, .5, colour, 1)
        return LaneResult(float(np.clip((centre - w / 2) / (w / 2), -1, 1)),
                          confidence, float(centre), left is not None, right is not None,
                          overlay, estimated, age)
