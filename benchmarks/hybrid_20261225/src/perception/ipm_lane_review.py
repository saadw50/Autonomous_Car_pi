"""Bird's-eye tape tracing and association in projected image coordinates."""
from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations
from math import atan, degrees, hypot, isfinite

import cv2
import numpy as np

from perception.lane import LaneDetector


MIN_WIDTH_RATIO = 0.60
MAX_WIDTH_RATIO = 1.40
ROW_STEP = 10
MIN_ROWS = 6


@dataclass
class Tape:
    points: dict[int, float]
    x: float
    slope: float

    @property
    def support(self):
        return len(self.points)

    def crosses(self, row, tolerance=15):
        """Require this same trace to have measured support on both sides of a row."""
        return (
            any(row - tolerance <= y < row for y in self.points)
            and any(row <= y <= row + tolerance for y in self.points)
        )


@dataclass
class Observation:
    tapes: list[Tape]
    scene_ok: bool
    far_only: int
    coverage: float
    dark_ratio: float


@dataclass
class Review:
    state: str
    reason: str
    left: Tape | None = None
    right: Tape | None = None
    guess_x: float | None = None
    pair_age_s: float | None = None
    duplicate_count: int = 0
    match_error_px: float | None = None


def _runs(strip, valid, max_width):
    present = (np.count_nonzero(strip, axis=0) >= 3).astype(np.uint8)
    closed = cv2.morphologyEx(present[None], cv2.MORPH_CLOSE, np.ones((1, 5), np.uint8))[0]
    transitions = np.diff(np.r_[0, closed, 0].astype(np.int8))
    for start, stop in zip(np.flatnonzero(transitions == 1), np.flatnonzero(transitions == -1)):
        if 3 <= stop - start <= max_width and start >= 2 and stop + 2 <= len(valid):
            if valid[start - 2:stop + 2].all():
                yield (start + stop - 1) / 2


def trace_tape_runs(mask, valid, rows, *, max_width, max_gap, lateral_slope, skip_crowded=False):
    """Associate the centres of filled tape runs across sampled rows."""
    traces = []
    for y in rows:
        runs = list(_runs(mask[y - 2:y + 3], valid[y], max_width=max_width))
        if len(runs) > (20 if skip_crowded else 24):
            if skip_crowded:
                continue
            return []
        matches = []
        for index, trace in enumerate(traces):
            prev_y, prev_x = trace[-1]
            gap = prev_y - y
            if gap > max_gap:
                continue
            slope = 0.0
            if len(trace) >= 2:
                old_y, old_x = trace[-2]
                slope = (prev_x - old_x) / (prev_y - old_y)
            predicted = prev_x - gap * slope
            for run_index, centre in enumerate(runs):
                error = abs(centre - predicted)
                if abs(centre - prev_x) <= lateral_slope * gap and error <= 4 + .9 * gap:
                    matches.append((error, index, run_index))
        used_traces, used_runs = set(), set()
        for _, index, run_index in sorted(matches):
            if index not in used_traces and run_index not in used_runs:
                traces[index].append((y, runs[run_index]))
                used_traces.add(index)
                used_runs.add(run_index)
        traces.extend([(y, centre)] for i, centre in enumerate(runs) if i not in used_runs)
    return traces


def trace_tape(mask, valid, anchor_y, width):
    """Keep measured tape traces that reach the lane comparison row."""
    rows = range(anchor_y + ((mask.shape[0] - 4 - anchor_y) // ROW_STEP) * ROW_STEP, 3, -ROW_STEP)
    traces = trace_tape_runs(mask, valid, rows, max_width=.22 * width, max_gap=2 * ROW_STEP, lateral_slope=1.5)
    tapes, far_only = [], 0
    for trace in traces:
        if len(trace) < MIN_ROWS:
            continue
        points = dict(trace)
        if anchor_y not in points:
            far_only += max(points) < anchor_y
            continue
        local = [(y, x) for y, x in trace if abs(y - anchor_y) <= 5 * ROW_STEP]
        if len(local) < 4:
            continue
        ys, xs = np.asarray(local).T
        slope = float(np.polyfit(ys - anchor_y, xs, 1)[0])
        tapes.append(Tape(points, points[anchor_y], slope))
    return tapes, far_only


def project_tape_mask(geometry, frame, *, source_tape=None):
    """Return the projected tape mask and the image-space scene checks."""
    if frame.shape[:2] != geometry.camera_visible.shape:
        raise ValueError(f"Calibration expects images sized {geometry.camera_visible.shape[::-1]}")
    light = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)[:, :, 0]
    binary = geometry.base._mask_tape(frame) if source_tape is None else source_tape.copy()
    binary[(light < 165) | ~geometry.camera_visible] = 0
    values = light[geometry.scene_visible]
    coverage = float(np.count_nonzero(binary[geometry.scene_visible])) / len(values)
    ratio = float(np.median(values)) / max(1., float(np.percentile(values, 95)))
    scene_ok = coverage <= geometry.cfg.MAX_TAPE_COVERAGE and ratio <= geometry.cfg.MAT_DARK_RATIO_MAX
    mask = geometry.warp(binary, cv2.INTER_NEAREST) if scene_ok else None
    return mask, coverage, ratio


class BirdEyeReview:
    """Use four supplied tape centres to define an approximate ground-plane warp."""

    def __init__(self, cfg, corners, *, look_y=320, span=256, width=160., scene_bottom=None,
                 size=(512, 320), source_columns=None):
        self.cfg = cfg
        self.base = LaneDetector(cfg)
        self.size = size
        if not 40 <= width <= 320 or not 80 <= span <= 285:
            raise ValueError("Calibration rectangle must fit the bird's-eye canvas")
        self.width, self.centre = float(width), self.size[0] / 2
        self.image_size = (cfg.CAM_WIDTH, cfg.CAM_HEIGHT)
        source = np.asarray(corners, dtype=np.float32)
        if source.shape != (4, 2) or not np.isfinite(source).all():
            raise ValueError("Calibration needs four finite image points")
        if np.any(source < 0) or np.any(source >= self.image_size) or not cv2.isContourConvex(source):
            raise ValueError("Use a convex quadrilateral inside the source image")
        self.roi_top, self.roi_bottom = int(cfg.ROI_TOP_Y * cfg.CAM_HEIGHT), int(cfg.ROI_BOTTOM_Y * cfg.CAM_HEIGHT)
        if not self.roi_top + 12 <= look_y <= self.roi_bottom - 12:
            raise ValueError("The comparison row must be inside the steering area")
        near = self.size[1] - 30
        left, right = self.centre - self.width / 2, self.centre + self.width / 2
        target = np.float32([[left, near - span], [right, near - span], [right, near], [left, near]])
        self.matrix = cv2.getPerspectiveTransform(source, target)
        self.inverse = np.linalg.inv(self.matrix)
        self.anchor_y = self.project_camera_row(look_y)
        if not 20 <= self.anchor_y <= self.size[1] - 20:
            raise ValueError("Comparison row projects outside the usable bird's-eye canvas")
        camera_visible = np.zeros((cfg.CAM_HEIGHT, cfg.CAM_WIDTH), np.uint8)
        self.roi_left, self.roi_right = source_columns or (3, cfg.CAM_WIDTH - 3)
        camera_visible[self.roi_top:self.roi_bottom, self.roi_left:self.roi_right] = 255
        self.visible = self.warp(camera_visible, cv2.INTER_NEAREST) > 0
        self.camera_visible = camera_visible > 0
        bottom = self.roi_bottom if scene_bottom is None else scene_bottom
        if not self.roi_top < bottom <= self.roi_bottom:
            raise ValueError("The scene check must fit within the lane crop")
        self.scene_visible = self.camera_visible.copy()
        self.scene_visible[bottom:] = False

    def warp(self, image, interpolation=cv2.INTER_LINEAR):
        return cv2.warpPerspective(image, self.matrix, self.size, flags=interpolation)

    def project_camera_row(self, row):
        at_centre = np.float32([[[self.image_size[0] / 2, row]]])
        return round(float(cv2.perspectiveTransform(at_centre, self.matrix)[0, 0, 1]))

    def to_image(self, points):
        packed = np.asarray(points, dtype=np.float32).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(packed, self.inverse).reshape(-1, 2)

    def inspect(self, frame, *, source_tape=None):
        mask, coverage, ratio = project_tape_mask(self, frame, source_tape=source_tape)
        if mask is None:
            return Observation([], False, 0, coverage, ratio)
        tapes, far_only = trace_tape(mask, self.visible, self.anchor_y, self.width)
        return Observation(tapes, True, far_only, coverage, ratio)


def _normal_scale(left, right):
    return hypot(1, (left.slope + right.slope) / 2)


def _pair_width(left, right, width):
    scale = _normal_scale(left, right)
    separation = (right.x - left.x) / scale
    if not MIN_WIDTH_RATIO * width <= separation <= MAX_WIDTH_RATIO * width:
        return None
    if abs(degrees(atan(left.slope) - atan(right.slope))) > 32:
        return None
    rows = left.points.keys() & right.points.keys()
    if len(rows) < 5:
        return None
    gaps = np.array([(right.points[y] - left.points[y]) / scale for y in rows])
    in_range = (gaps >= MIN_WIDTH_RATIO * width) & (gaps <= MAX_WIDTH_RATIO * width)
    if np.mean(in_range) < .75:
        return None
    return separation


class LaneStateReview:
    """Assign visible runs to EMA positions and independently expire one-edge estimates."""

    def __init__(self, timeout, width=160., centre=256., *, pairs_to_lock=5, learn_width=False):
        if not isfinite(timeout) or timeout <= 0:
            raise ValueError("Timeout must be positive and finite")
        self.timeout, self.width, self.centre = timeout, width, centre
        self.pairs_to_lock = pairs_to_lock
        self.learn_width = learn_width
        self.time = None
        self._reset()

    def _reset(self):
        self.predicted = None
        self.last_pair = None
        self.pairs = 0
        self.single_side = None
        self.estimate_width = self.width

    def _deduplicate(self, tapes):
        reference = self.predicted or (self.centre - self.width / 2, self.centre + self.width / 2)
        ranked = sorted(tapes, key=lambda tape: (
            min(abs(tape.x - x) for x in reference) - .45 * tape.support, -tape.support,
        ))
        distinct = []
        for tape in ranked:
            if all(abs(tape.x - other.x) / _normal_scale(tape, other) >= MIN_WIDTH_RATIO * self.width
                   for other in distinct):
                distinct.append(tape)
        return sorted(distinct, key=lambda tape: tape.x), len(ranked) - len(distinct)

    def _pair_candidates(self, tapes):
        for left, right in combinations(tapes, 2):
            width = _pair_width(left, right, self.width)
            if width is None:
                continue
            midpoint = (left.x + right.x) / 2
            score = abs(width - self.width)
            if self.predicted is not None:
                errors = abs(left.x - self.predicted[0]), abs(right.x - self.predicted[1])
                if max(errors) > .30 * self.width:
                    continue
                score += sum(errors)
            else:
                if abs(midpoint - self.centre) > .55 * self.width:
                    continue
                score += abs(midpoint - self.centre)
            yield score, left, right, width

    def update(self, obs, stamp, *, confirm_y=None):
        result = self._update(obs, stamp)
        if confirm_y is None or result.state == "STOP":
            return result
        if any(tape is not None and tape.crosses(confirm_y) for tape in (result.left, result.right)):
            return result
        self._reset()
        return Review("STOP", "selected tracks do not reach the near comparison row",
                      pair_age_s=result.pair_age_s, duplicate_count=result.duplicate_count)

    def _update(self, obs, stamp):
        if not isfinite(stamp) or (self.time is not None and stamp <= self.time):
            raise ValueError("Replay timestamps must strictly increase")
        if self.time is not None and stamp - self.time > .6:
            self._reset()
        self.time = stamp
        age = stamp - self.last_pair if self.last_pair is not None else None
        tapes, duplicates = self._deduplicate(obs.tapes) if obs.scene_ok else ([], 0)

        def stop(reason):
            self._reset()
            return Review("STOP", reason, pair_age_s=age, duplicate_count=duplicates)

        if not obs.scene_ok:
            return stop("scene rejected")
        if not tapes:
            return stop("no supported tape at steering row")
        pairs = sorted(self._pair_candidates(tapes), key=lambda pair: pair[0])
        if pairs:
            if len(pairs) > 1 and pairs[1][0] - pairs[0][0] < .12 * self.width:
                return stop("ambiguous boundary pair")
            _, left, right, width = pairs[0]
            measured = left.x, right.x
            self.predicted = tuple(.65 * new + .35 * old
                                   for new, old in zip(measured, self.predicted or measured))
            self.last_pair = stamp
            if self.learn_width:
                self.estimate_width = .25 * width + .75 * self.estimate_width if self.pairs else width
            self.pairs += 1
            self.single_side = None
            state = "PAIR" if self.pairs >= self.pairs_to_lock else "ACQUIRING"
            return Review(state, "two distinct observed tapes", left, right, duplicate_count=duplicates)
        if self.pairs < self.pairs_to_lock or age is None:
            return stop("no acquired pair")
        if age > self.timeout:
            return stop("single-edge timeout")
        matches = sorted(
            ((abs(tape.x - x), side, tape) for side, x in enumerate(self.predicted) for tape in tapes
             if abs(tape.x - x) <= .24 * self.width),
            key=lambda match: match[0],
        )
        if not matches or (len(matches) > 1 and matches[1][0] - matches[0][0] < .14 * self.width):
            return stop("no unambiguous match to a predicted edge")
        error, side, tape = matches[0]
        if self.single_side is not None and self.single_side != side:
            return stop("visible side changed without a confirmed pair")
        self.single_side = side
        # Shift the association model using the visible side only. Hold width and pair time.
        shift = .65 * (tape.x - self.predicted[side])
        self.predicted = tuple(x + shift for x in self.predicted)
        # At a shared row, a local normal distance W corresponds to W*sqrt(1+slope^2).
        guess = tape.x + (1 if side == 0 else -1) * self.estimate_width * hypot(1, tape.slope)
        return Review("SINGLE_EDGE", "matched one predicted edge",
                      left=tape if side == 0 else None, right=tape if side == 1 else None,
                      guess_x=guess, pair_age_s=age, duplicate_count=duplicates, match_error_px=error)
