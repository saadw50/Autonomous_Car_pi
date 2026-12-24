"""Detect visible bends from paired tape traces for a camera preview."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from math import atan, degrees, isfinite

import cv2
import numpy as np

from perception.camera import IMX708_CROPPED_VIEW_RECT, IMX708_FULL_VIEW_SIZE
from perception.ipm_lane_review import BirdEyeReview, LaneStateReview, Review, Tape
from perception.lookahead_bends import LookAheadBend, LookAheadBends
from perception.sliding_birdseye import inspect_sliding_windows
from perception.track_lane import track_lane_config
from perception.unet_tape import BirdEyeUnet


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


def _parallel_tapes(left: Tape, right: Tape, expected_width: float) -> bool:
    rows = np.array(sorted(left.points.keys() & right.points.keys()))
    if len(rows) < 7 or np.ptp(rows) < 90 or np.max(np.diff(rows)) > 20:
        return False
    observed = np.column_stack([[tape.points[row] for row in rows] for tape in (left, right)])
    slopes, offsets = np.polyfit(rows, observed, 1)
    deviations = np.abs(observed - (rows[:, None] * slopes + offsets))
    if np.percentile(deviations, 90, axis=0).max() > .025 * expected_width:
        return False
    if abs(degrees(atan(slopes[0]) - atan(slopes[1]))) > 10:
        return False
    widths = (observed[:, 1] - observed[:, 0]) / np.hypot(1., slopes.mean())
    narrow, wide = np.percentile(widths, [10, 90]) / expected_width
    return .62 <= narrow and wide <= 1.38 and wide - narrow <= .22


@dataclass(frozen=True)
class TurnPreviewFrame:
    lane: Review
    curve: CurveFit | None
    label: str
    candidate: str
    lookahead: LookAheadBend | None = None
    direction_source: str = ''


def reproject_cropped_frame(image):
    """Place a recorded crop at its measured position in the full-sensor image."""
    if image.shape[:2] != (480, 640):
        raise ValueError('Cropped replay requires a recorded 640 x 480 camera image')
    x, y, width, height = IMX708_CROPPED_VIEW_RECT
    output_width, output_height = IMX708_FULL_VIEW_SIZE
    frame = np.zeros((output_height, output_width, 3), dtype=image.dtype)
    frame[y:y + height, x:x + width] = cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
    return frame


def _project_full_view(cfg, *, map_corners):
    """Preserve the original ground scale and extend the search around it."""
    x, y, width, height = IMX708_CROPPED_VIEW_RECT
    _, output_height = IMX708_FULL_VIEW_SIZE
    sx, sy = width / cfg.CAM_WIDTH, height / cfg.CAM_HEIGHT
    if map_corners:
        cfg.TRACK_WARP_CORNERS = [(x + px * sx, y + py * sy) for px, py in cfg.TRACK_WARP_CORNERS]
    scene_top = round(y + cfg.ROI_TOP_Y * cfg.CAM_HEIGHT * sy)
    for setting in ('ROI_BOTTOM_Y', 'TRACK_SCENE_BOTTOM_Y'):
        old_y = getattr(cfg, setting) * cfg.CAM_HEIGHT
        setattr(cfg, setting, round(y + old_y * sy) / output_height)
    cfg.ROI_TOP_Y = 136 / output_height
    cfg.TRACK_LOOK_Y = round(y + cfg.TRACK_LOOK_Y * sy)
    cfg.TRACK_CONFIRM_Y = round(y + cfg.TRACK_CONFIRM_Y * sy)
    cfg.TOPHAT_KERNEL = max(3, round(cfg.TOPHAT_KERNEL * sx) | 1)
    cfg.CAM_WIDTH, cfg.CAM_HEIGHT = IMX708_FULL_VIEW_SIZE
    return scene_top


class TurnPreview:
    """Associate existing white-tape detections and confirm a bend over fresh frames."""

    def __init__(self, calibration=None, *, confirmation_frames=None, method='track', full_width=False,
                 cropped_replay=False, bend_profile=None, unet=None):
        if method not in ('track', 'sliding-window', 'unet-wide'):
            raise ValueError('Unknown turn-preview method')
        if method == 'unet-wide' and not full_width:
            raise ValueError('U-Net requires the 640 x 360 full-width camera profile')
        if unet is not None and method != 'unet-wide':
            raise ValueError('Only unet-wide accepts a U-Net model')
        if cropped_replay and not full_width:
            raise ValueError('Reprojected crops require the full-width preview')
        can_look_ahead = full_width and method in ('sliding-window', 'unet-wide')
        self.bend_profile = bend_profile or ('look-ahead' if can_look_ahead else 'paired-fit')
        if self.bend_profile not in ('look-ahead', 'paired-fit'):
            raise ValueError('Unknown bend profile')
        optimized = self.bend_profile == 'look-ahead'
        if optimized and not can_look_ahead:
            raise ValueError('Look-ahead requires full-width sliding-window or unet-wide detection')
        self.confirmation_frames = confirmation_frames if confirmation_frames is not None else (2 if optimized else 3)
        if self.confirmation_frames < 1:
            raise ValueError('Confirmation needs at least one frame')
        self.confirmation_window = self.confirmation_frames + int(optimized and self.confirmation_frames > 1)
        cfg = track_lane_config()
        calibration_size = (cfg.CAM_WIDTH, cfg.CAM_HEIGHT)
        full_calibration = False
        if calibration is not None:
            calibration_size_px = tuple(calibration['image_size_px'])
            full_calibration = full_width and calibration_size_px == IMX708_FULL_VIEW_SIZE
            if calibration_size_px != calibration_size and not full_calibration:
                raise ValueError('Calibration size must match the recorded crop or the active full-width view')
            cfg.TRACK_WARP_CORNERS = calibration['source_tl_tr_br_bl']
            cfg.TRACK_WARP_WIDTH = calibration['destination_width_px']
            cfg.TRACK_WARP_SPAN = calibration['destination_span_px']
        size = (512, 320)
        source_columns = None
        if full_width:
            scene_top = _project_full_view(cfg, map_corners=not full_calibration)
            crop_x, _, crop_width, _ = IMX708_CROPPED_VIEW_RECT
            size = (800, 368)
            if cropped_replay:
                source_columns = (crop_x, crop_x + crop_width)
        self.geometry = BirdEyeReview(cfg, cfg.TRACK_WARP_CORNERS, look_y=cfg.TRACK_LOOK_Y,
                                      span=cfg.TRACK_WARP_SPAN, width=cfg.TRACK_WARP_WIDTH,
                                      scene_bottom=int(cfg.CAM_HEIGHT * cfg.TRACK_SCENE_BOTTOM_Y),
                                      size=size, source_columns=source_columns)
        if full_width:
            self.geometry.scene_visible[:scene_top] = False
            self.geometry.scene_visible[:, :crop_x] = False
            self.geometry.scene_visible[:, crop_x + crop_width:] = False
        self._confirm_y = self.geometry.project_camera_row(cfg.TRACK_CONFIRM_Y)
        if not self.geometry.anchor_y < self._confirm_y < self.geometry.size[1] - 2:
            raise ValueError('Calibration must keep the near confirmation row in the bird\'s-eye view')
        # Wide-view profiles use the short one-edge interval, including during control.
        cfg.LANE_ESTIMATE_MAX_AGE_S = .5
        self._method = method
        self._unet = unet
        if method == 'unet-wide' and self._unet is None:
            self._unet = BirdEyeUnet()
        self._lookahead = LookAheadBends(self.geometry) if optimized else None
        self.reset()

    def reset(self):
        cfg = self.geometry.cfg
        self._tracker = LaneStateReview(cfg.LANE_ESTIMATE_MAX_AGE_S, self.geometry.width,
                                        self.geometry.centre, pairs_to_lock=cfg.LANE_MODEL_MIN_PAIRS,
                                        learn_width=True)
        self._votes = deque(maxlen=self.confirmation_window)

    def process(self, image, stamp) -> TurnPreviewFrame:
        previous = self._tracker.time
        if not isfinite(stamp) or stamp < 0 or (previous is not None and stamp <= previous):
            raise ValueError('Preview requires strictly increasing, finite camera times')
        if previous is not None and stamp - previous > .6:
            self._votes.clear()
        source_tape = None
        if self._unet is not None:
            source_tape = self._unet.predict(image, self.geometry)
        elif self._lookahead is not None:
            if image.shape[:2] != self.geometry.camera_visible.shape:
                raise ValueError(f'Calibration expects images sized {self.geometry.image_size}')
            source_tape = self.geometry.base._mask_tape(image)
        if self._method == 'sliding-window':
            observation = inspect_sliding_windows(image, self.geometry, source_tape=source_tape)
        elif self._unet is not None:
            observation = self.geometry.inspect(image, source_tape=source_tape)
        else:
            observation = self.geometry.inspect(image)
        selected = self._tracker.update(observation, stamp, confirm_y=self._confirm_y)
        fit = None
        pair_observed = selected.left is not None and selected.right is not None
        if pair_observed:
            fit = fit_tape_pair(selected.left, selected.right, self.geometry.width)
        candidate = fit.label if fit is not None else 'UNCLEAR'
        direction_source = 'paired tape fit' if candidate != 'UNCLEAR' else ''
        lookahead = None
        if self._lookahead is not None and observation.scene_ok:
            lookahead = self._lookahead.inspect(image, source_tape)
            if lookahead is not None:
                candidate = lookahead.label
                direction_source = 'tape ahead'
            elif candidate == 'UNCLEAR' and pair_observed and _parallel_tapes(
                    selected.left, selected.right, self.geometry.width):
                candidate = 'STRAIGHT'
                direction_source = 'parallel tapes'
        self._votes.append(candidate)
        opposite = {'LEFT': 'RIGHT', 'RIGHT': 'LEFT'}.get(candidate)
        confirmed = self._votes.count(candidate) >= self.confirmation_frames and opposite not in self._votes
        return TurnPreviewFrame(selected, fit, candidate if confirmed else 'UNCLEAR', candidate,
                                lookahead, direction_source)
