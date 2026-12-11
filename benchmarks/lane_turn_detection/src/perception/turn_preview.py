"""Detect visible bends from paired tape traces for a camera preview."""

from __future__ import annotations

from dataclasses import dataclass
from math import atan, degrees, isfinite

import numpy as np

from perception.ipm_lane_review import BirdEyeReview, LaneStateReview, Review, Tape
from perception.track_lane import track_lane_config


@dataclass(frozen=True)
class CurveFit:
    label: str
    heading_change: float
    left: np.ndarray
    right: np.ndarray


def fit_tape_pair(left: Tape, right: Tape, expected_width: float) -> CurveFit | None:
    """Fit x against forward distance using only rows observed on both tapes."""
    rows = np.array(sorted(left.points.keys() & right.points.keys(), reverse=True))
    if len(rows) < 7 or np.max(-np.diff(rows)) > 20:
        return None
    span = float(rows[0] - rows[-1])
    if span < 80:
        return None
    forward = (rows[0] - rows) / span
    observed = np.array([[left.points[y], right.points[y]] for y in rows])
    if not np.isfinite(observed).all() or np.any(observed[:, 1] <= observed[:, 0]):
        return None
    coefs = np.polyfit(forward, observed, 2)
    fitted = np.column_stack([np.polyval(coef, forward) for coef in coefs.T])
    residual = np.abs(observed - fitted)
    if np.percentile(residual, 90, axis=0).max() > .04 * expected_width:
        return None

    mid = np.mean(coefs, axis=1)
    slopes = (2 * mid[0] * forward + mid[1]) / span
    normal_widths = (observed[:, 1] - observed[:, 0]) / np.hypot(1, slopes)
    low, high = np.percentile(normal_widths, [10, 90])
    if low < .60 * expected_width or high > 1.40 * expected_width or high - low > .30 * expected_width:
        return None

    def heading_change(coef):
        near_slope = coef[1] / span
        far_slope = (2 * coef[0] + coef[1]) / span
        return degrees(atan(far_slope) - atan(near_slope))

    change = heading_change(mid)
    edge_changes = [heading_change(coef) for coef in coefs.T]
    # Compare the midpoint to the straight chord through the endpoints. This
    # rejects small deviations from tape texture and subpixel quantization.
    sagitta = abs(mid[0]) / 4
    if change >= 10 and min(edge_changes) >= 5 and sagitta >= 2.5:
        label = 'RIGHT'
    elif change <= -10 and max(edge_changes) <= -5 and sagitta >= 2.5:
        label = 'LEFT'
    elif abs(change) <= 5 and max(abs(v) for v in edge_changes) <= 8:
        label = 'STRAIGHT'
    else:
        label = 'UNCLEAR'

    sample = np.linspace(0, 1, 64)
    sample_y = rows[0] - span * sample
    left_fit, right_fit = (np.column_stack((np.polyval(coef, sample), sample_y)) for coef in coefs.T)
    return CurveFit(label, change, left_fit, right_fit)


@dataclass(frozen=True)
class TurnPreviewFrame:
    lane: Review
    curve: CurveFit | None
    label: str


class TurnPreview:
    """Associate existing white-tape detections and confirm a bend over fresh frames."""

    def __init__(self, calibration=None, *, confirmation_frames=3):
        if confirmation_frames < 1:
            raise ValueError('Confirmation needs at least one frame')
        cfg = track_lane_config()
        if calibration is not None:
            if calibration['image_size_px'] != [cfg.CAM_WIDTH, cfg.CAM_HEIGHT]:
                raise ValueError('The preview expects a 640 x 480 camera calibration')
            cfg.TRACK_WARP_CORNERS = calibration['source_tl_tr_br_bl']
            cfg.TRACK_WARP_WIDTH = calibration['destination_width_px']
            cfg.TRACK_WARP_SPAN = calibration['destination_span_px']
        self.geometry = BirdEyeReview(cfg, cfg.TRACK_WARP_CORNERS, look_y=cfg.TRACK_LOOK_Y,
                                      span=cfg.TRACK_WARP_SPAN, width=cfg.TRACK_WARP_WIDTH,
                                      scene_bottom=int(cfg.CAM_HEIGHT * cfg.TRACK_SCENE_BOTTOM_Y))
        self._confirm_y = self.geometry.project_camera_row(cfg.TRACK_CONFIRM_Y)
        if not self.geometry.anchor_y < self._confirm_y < self.geometry.size[1] - 2:
            raise ValueError('Calibration must keep the near confirmation row in the bird\'s-eye view')
        self._tracker = LaneStateReview(.5, self.geometry.width, self.geometry.centre,
                                       pairs_to_lock=cfg.LANE_MODEL_MIN_PAIRS, learn_width=True)
        self._confirmation_frames = confirmation_frames
        self._candidate = 'UNCLEAR'
        self._streak = 0

    def process(self, image, stamp) -> TurnPreviewFrame:
        previous = self._tracker.time
        if not isfinite(stamp) or stamp < 0 or (previous is not None and stamp <= previous):
            raise ValueError('Preview requires strictly increasing, finite camera times')
        if previous is not None and stamp - previous > .6:
            self._streak = 0
        selected = self._tracker.update(self.geometry.inspect(image), stamp, confirm_y=self._confirm_y)
        fit = None
        if selected.left is not None and selected.right is not None:
            fit = fit_tape_pair(selected.left, selected.right, self.geometry.width)
        candidate = fit.label if fit is not None else 'UNCLEAR'
        self._streak = self._streak + 1 if candidate == self._candidate else 1
        self._candidate = candidate
        label = candidate if self._streak >= self._confirmation_frames else 'UNCLEAR'
        return TurnPreviewFrame(selected, fit, label)
