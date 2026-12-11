"""
lane.py - lane detection that survives changing light.

Fixes every problem in the original lane_tester.py / "move new.py":

  * Adaptive tape extraction (LAB L-channel + Otsu) instead of a hardcoded
    threshold of 210 that dies the moment the lighting changes.
  * Trapezoidal ROI, not a rectangle.
  * Segments split into LEFT and RIGHT lanes by slope sign, each fitted with a
    line (np.polyfit) and extrapolated to the bottom row. The lane centre is the
    midpoint of the two - NOT the mean of every Hough x1, which mixed both lanes
    and all the noise into one jittery number.
  * Learns projected lane width from consecutive measured pairs, then uses a
    current visible edge for a short, explicitly marked missing-edge estimate.
  * Optional bird's-eye warp so offset can be reported as a physical-ish value.

The main entry point is LaneDetector.process(frame) -> LaneResult.
Everything is pure OpenCV/NumPy, so this module runs and can be scored on a
laptop against saved images (see tools/score_detector.py).
"""

from __future__ import annotations

from dataclasses import dataclass
from collections import deque
import math
import time

import cv2
import numpy as np

try:
    from .. import config
except (ImportError, ValueError):
    import os, sys
    sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    import config


@dataclass
class LaneResult:
    offset: float          # normalized cross-track error in [-1, 1]; + = car left of centre
    confidence: float      # 0..1
    lane_center_px: float  # pixel x of the lane centre at the road ROI's bottom
    left_found: bool
    right_found: bool
    overlay: np.ndarray | None = None  # annotated frame for debugging/logging
    estimated: bool = False           # exactly one observed edge plus recent measured width
    estimate_age_s: float = 0.0


def lane_is_usable(lane, cfg=config, allow_estimate=True):
    """One shared gate for steering and readiness; observed flags stay truthful."""
    if (not math.isfinite(lane.offset) or not math.isfinite(lane.confidence) or
            lane.confidence < cfg.LANE_MIN_CONFIDENCE):
        return False
    if lane.left_found and lane.right_found:
        return not lane.estimated
    return bool(allow_estimate and lane.estimated and
                (lane.left_found != lane.right_found) and
                0 <= lane.estimate_age_s <= cfg.LANE_ESTIMATE_MAX_AGE_S)


class LaneWidthTracker:
    """Short-lived image-plane geometry, never an open-loop steering prediction."""
    def __init__(self, cfg=config):
        self.cfg = cfg
        self.widths = deque(maxlen=cfg.LANE_MODEL_MIN_PAIRS)
        self.last_pair = None
        self.last_at = None
        self.image_width = None

    def reset(self):
        self.widths.clear()
        self.last_pair = self.last_at = self.image_width = None

    def update(self, left, right, image_width, now, scene_ok=True):
        # Return centre, confidence, inferred flag, age. Missing/invalid inputs
        # never create width measurements or extend the last-pair timestamp.
        c, w = self.cfg, image_width
        if (not scene_ok or not math.isfinite(now) or w <= 0 or
                any(x is not None and not math.isfinite(x) for x in (left, right))):
            self.reset()
            return None, 0., False, 0.
        if self.image_width != w or (self.last_at is not None and
                not 0 <= now - self.last_at <= c.LANE_ESTIMATE_MAX_AGE_S):
            self.reset()
        self.image_width = w
        if left is not None and right is not None:
            width, centre = right - left, (left + right) / 2
            if not (c.LANE_MODEL_MIN_WIDTH*w <= width <= c.LANE_MODEL_MAX_WIDTH*w and
                    0 <= centre <= w and -.5*w <= left < right <= 1.5*w):
                self.reset()
                return None, 0., False, 0.
            if self.last_pair is not None:
                old_l, old_r = self.last_pair
                if (max(abs(left-old_l), abs(right-old_r)) > c.LANE_MODEL_MAX_SHIFT*w or
                        abs(width-float(np.median(self.widths))) > c.LANE_MODEL_MAX_WIDTH_CHANGE*w):
                    self.reset()
                    self.image_width = w
            if now != self.last_at:
                self.widths.append(width)
            self.last_pair, self.last_at = (left, right), now
            return centre, 1., False, 0.
        if left is None and right is None:
            self.reset()
            return None, 0., False, 0.
        if self.last_pair is None or len(self.widths) < c.LANE_MODEL_MIN_PAIRS:
            # Incomplete acquisition cannot be assembled from isolated pairs.
            self.reset()
            return None, .5, False, 0.
        visible = left if left is not None else right
        old_visible = self.last_pair[0 if left is not None else 1]
        if abs(visible-old_visible) > c.LANE_MODEL_MAX_SHIFT*w:
            self.reset()
            return None, .5, False, 0.
        width = float(np.median(self.widths))
        centre = left + width/2 if left is not None else right - width/2
        if not 0 <= centre <= w:
            self.reset()
            return None, 0., False, 0.
        age = now-self.last_at
        # Confidence reflects a bounded estimate, not a second observed edge.
        return centre, .85-.10*(age/c.LANE_ESTIMATE_MAX_AGE_S), True, age


class LaneDetector:
    def __init__(self, cfg=config, clock=time.monotonic):
        self.cfg = cfg
        self._clock = clock
        self._tracker = LaneWidthTracker(cfg)
        self._last_center = None
        self._warp_M = None
        self._warp_size = None

    # -- preprocessing ------------------------------------------------------
    def _mask_tape(self, frame):
        """Return a binary image of the bright lane tape, robust to uneven
        light, glare, and wood-grain texture.

        White top-hat keeps thin bright structures (tape) and removes large
        bright regions (wood floor, glare, windows) and slow lighting
        gradients. CLAHE first so it behaves the same in dim and bright frames.
        Set config.USE_TOPHAT = False to fall back to the old global-Otsu path.
        """
        lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
        l = lab[:, :, 0]

        if not self.cfg.USE_TOPHAT:
            l = cv2.GaussianBlur(l, (5, 5), 0)
            thr, binary = cv2.threshold(l, 0, 255,
                                        cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            if self.cfg.LANE_L_BIAS:
                _, binary = cv2.threshold(l, min(255, thr + self.cfg.LANE_L_BIAS),
                                          255, cv2.THRESH_BINARY)
            return binary

        clahe = cv2.createCLAHE(clipLimit=self.cfg.CLAHE_CLIP,
                                tileGridSize=(8, 8))
        l = clahe.apply(l)
        k = self.cfg.TOPHAT_KERNEL
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        tophat = cv2.morphologyEx(l, cv2.MORPH_TOPHAT, kernel)
        # Otsu on the top-hat, but floor it at TOPHAT_MIN so flat/low-contrast
        # wood produces (almost) no mask instead of noise.
        thr, _ = cv2.threshold(tophat, 0, 255,
                               cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        thr = max(thr, self.cfg.TOPHAT_MIN)
        _, binary = cv2.threshold(tophat, thr, 255, cv2.THRESH_BINARY)

        # Brightness gate: real tape is genuinely white. AND-ing with an
        # absolute brightness mask on the original L kills mid-gray wood grain,
        # whose streaks are thin (survive top-hat) but not white.
        bright = cv2.threshold(lab[:, :, 0], self.cfg.BRIGHT_MIN, 255,
                               cv2.THRESH_BINARY)[1]
        binary = cv2.bitwise_and(binary, bright)

        # A calibrated white-tape trial may also reject strongly coloured
        # bright edges (for example wood grain). Disabled by default. Missing
        # tape remains missing and is handled by the existing confidence gate.
        saturation_limit = getattr(self.cfg, 'LANE_MAX_SATURATION', None)
        if saturation_limit is not None:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            neutral = cv2.inRange(hsv[:, :, 1], 0, int(saturation_limit))
            binary = cv2.bitwise_and(binary, neutral)

        # clean speckle
        binary = cv2.morphologyEx(
            binary, cv2.MORPH_OPEN,
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
        return binary

    def _roi_poly(self, w, h):
        c = self.cfg
        bottom = int(c.ROI_BOTTOM_Y * h)
        return np.array([[
            (int(c.ROI_BOTTOM_LEFT * w), bottom),
            (int(c.ROI_BOTTOM_RIGHT * w), bottom),
            (int(c.ROI_TOP_RIGHT * w), int(c.ROI_TOP_Y * h)),
            (int(c.ROI_TOP_LEFT * w), int(c.ROI_TOP_Y * h)),
        ]], np.int32)

    def _roi(self, img):
        h, w = img.shape[:2]
        mask = np.zeros_like(img)
        cv2.fillPoly(mask, self._roi_poly(w, h), 255)
        return cv2.bitwise_and(img, mask)

    # -- geometry -----------------------------------------------------------
    @staticmethod
    def _fit_x_at(segments, y_eval):
        """Fit x = m*y + b to a set of segments, return x at y_eval or None."""
        xs, ys = [], []
        for x1, y1, x2, y2 in segments:
            xs += [x1, x2]
            ys += [y1, y2]
        if len(xs) < 2:
            return None
        # fit x as a function of y (lanes are near-vertical)
        m, b = np.polyfit(ys, xs, 1)
        return m * y_eval + b

    def process(self, frame, frame_time=None) -> LaneResult:
        c = self.cfg
        h, w = frame.shape[:2]
        binary = self._mask_tape(frame)

        # Coverage guard: how much of the ROI did the tape mask fill? A sane
        # lane is a few thin lines (small coverage). A flood means glare or bare
        # wood - we still try to fit, but cap the confidence so the car doesn't
        # trust a hallucinated lane.
        roi_mask = np.zeros(binary.shape, np.uint8)
        cv2.fillPoly(roi_mask, self._roi_poly(w, h), 255)
        roi_area = int(np.count_nonzero(roi_mask)) or 1
        coverage = np.count_nonzero(cv2.bitwise_and(binary, roi_mask)) / roi_area
        glare = coverage > c.MAX_TAPE_COVERAGE

        # On-track check: the mat is dark and carries bright tape, so the ROI's
        # median sits far below its bright peak. Bare wood/floor is uniformly
        # mid-toned, so median and peak are close. Using the RATIO (not an
        # absolute brightness) keeps this correct under auto-exposure and in
        # brighter or dimmer rooms.
        l_full = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)[:, :, 0]
        roi_vals = l_full[roi_mask > 0]
        roi_median = float(np.median(roi_vals))
        roi_p95 = float(np.percentile(roi_vals, 95))
        dark_ratio = roi_median / max(1.0, roi_p95)
        off_track = dark_ratio > c.MAT_DARK_RATIO_MAX

        edges = cv2.Canny(binary, 50, 150)
        cropped = cv2.bitwise_and(edges, roi_mask)
        lines = cv2.HoughLinesP(cropped, 1, np.pi / 180, c.HOUGH_THRESHOLD,
                                minLineLength=c.HOUGH_MIN_LINE,
                                maxLineGap=c.HOUGH_MAX_GAP)

        left, right = [], []
        if lines is not None:
            # OpenCV 4 returns (N, 1, 4); OpenCV 5 returns (N, 4). Normalize so
            # the same code runs on the Pi (cv2 4.x) and a laptop (cv2 5.x).
            for ln in np.asarray(lines).reshape(-1, 4):
                x1, y1, x2, y2 = ln
                if x2 == x1:
                    slope = 999.0
                else:
                    slope = (y2 - y1) / (x2 - x1)
                if abs(slope) < c.MIN_ABS_SLOPE:
                    continue  # near-horizontal -> not a lane edge
                # left-lane edges rise to the right (negative slope in image
                # coords); right-lane edges fall. Also split by x position.
                mid_x = (x1 + x2) / 2
                if slope < 0 and mid_x < w * 0.6:
                    left.append((x1, y1, x2, y2))
                elif slope > 0 and mid_x > w * 0.4:
                    right.append((x1, y1, x2, y2))

        # Line-support guard: a real lane edge is backed by a lot of line
        # length. Scattered short wood-grain segments fall below the floor and
        # are discarded, so texture can't masquerade as a lane.
        def support(segs):
            return sum(((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5
                       for x1, y1, x2, y2 in segs)
        if support(left) < c.MIN_SEG_SUPPORT:
            left = []
        if support(right) < c.MIN_SEG_SUPPORT:
            right = []

        # Estimate the centre on visible road, above the car body and cables.
        y_eval = int(c.ROI_BOTTOM_Y * h) - 1
        lx = self._fit_x_at(left, y_eval) if left else None
        rx = self._fit_x_at(right, y_eval) if right else None

        left_found = lx is not None
        right_found = rx is not None

        center, conf, estimated, age = self._tracker.update(
            lx, rx, w, self._clock() if frame_time is None else frame_time,
            scene_ok=not (off_track or glare))
        if center is None:
            center = self._last_center if self._last_center is not None else w / 2

        # Off the mat (bright wood/floor) -> reject outright, no matter what
        # lines were fitted. A flooded mask (glare) on the mat -> distrust.
        if off_track:
            conf = 0.0
            left_found = right_found = False

        # smooth
        if self._last_center is not None and conf > 0:
            a = c.LANE_SMOOTHING
            center = a * self._last_center + (1 - a) * center
        if conf > 0:
            self._last_center = center
        else:
            self._last_center = None

        offset = (center - w / 2) / (w / 2)   # [-1, 1], + means lane centre is right
        # cross-track error the controller uses: car should steer toward centre.
        # We define offset as (lane_center - image_center); + -> steer right.

        overlay = self._draw(frame, left, right, center)
        if estimated:
            cv2.putText(overlay, f'ONE EDGE + MODEL {age:.2f}s', (8, h-14),
                        cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 200, 255), 1)
        return LaneResult(offset=float(np.clip(offset, -1, 1)),
                          confidence=conf, lane_center_px=float(center),
                          left_found=left_found, right_found=right_found,
                          overlay=overlay, estimated=estimated, estimate_age_s=age)

    # -- debug drawing ------------------------------------------------------
    def _draw(self, frame, left, right, center):
        img = frame.copy()
        h, w = img.shape[:2]
        y_eval = int(self.cfg.ROI_BOTTOM_Y * h) - 1
        for grp, col in ((left, (0, 0, 255)), (right, (255, 0, 0))):
            for x1, y1, x2, y2 in grp:
                cv2.line(img, (x1, y1), (x2, y2), col, 3)
        cv2.polylines(img, self._roi_poly(w, h), True, (90, 140, 90), 1)
        cv2.line(img, (w // 2, y_eval), (w // 2, y_eval - 40), (200, 200, 200), 1)
        cv2.circle(img, (int(center), y_eval), 8, (0, 255, 0), -1)
        return img

    # -- optional bird's-eye warp (calibrate the src points on your car) ----
    def make_birdseye(self, w, h):
        """Perspective transform mapping the trapezoidal road to a rectangle.
        Calibrate src against a printed grid on the floor for real cm output."""
        c = self.cfg
        src = np.float32([
            [c.ROI_TOP_LEFT * w, c.ROI_TOP_Y * h],
            [c.ROI_TOP_RIGHT * w, c.ROI_TOP_Y * h],
            [c.ROI_BOTTOM_RIGHT * w, c.ROI_BOTTOM_Y * h],
            [c.ROI_BOTTOM_LEFT * w, c.ROI_BOTTOM_Y * h]])
        dst = np.float32([[0, 0], [w, 0], [w, h], [0, 0 + h]])
        self._warp_M = cv2.getPerspectiveTransform(src, dst)
        self._warp_size = (w, h)
        return self._warp_M

    def warp(self, img):
        if self._warp_M is None:
            self.make_birdseye(img.shape[1], img.shape[0])
        return cv2.warpPerspective(img, self._warp_M, self._warp_size)


if __name__ == "__main__":
    import sys
    path = sys.argv[1] if len(sys.argv) > 1 else None
    if not path:
        print("usage: python -m perception.lane <image_or_video>")
        sys.exit(1)
    det = LaneDetector()
    img = cv2.imread(path)
    if img is not None:
        img = cv2.resize(img, (config.CAM_WIDTH, config.CAM_HEIGHT))
        r = det.process(img)
        print(f"offset={r.offset:+.3f} conf={r.confidence:.2f} "
              f"L={r.left_found} R={r.right_found}")
        cv2.imshow("lane", r.overlay); cv2.waitKey(0); cv2.destroyAllWindows()
    else:
        cap = cv2.VideoCapture(path)
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            frame = cv2.resize(frame, (config.CAM_WIDTH, config.CAM_HEIGHT))
            r = det.process(frame)
            cv2.putText(r.overlay, f"off={r.offset:+.2f} conf={r.confidence:.1f}",
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow("lane", r.overlay)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        cap.release(); cv2.destroyAllWindows()
