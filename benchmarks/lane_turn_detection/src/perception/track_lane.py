"""Lane detector for the marked course and recorded Pi camera pose."""
from __future__ import annotations

from dataclasses import replace
import math
import time
from types import SimpleNamespace

import cv2
import numpy as np

import config
from perception.ipm_lane_review import BirdEyeReview, LaneStateReview
from perception.lane import LaneResult


def track_lane_config(*, smooth_turn=False):
    settings = {key: getattr(config, key) for key in dir(config) if key.isupper()}
    settings.update(
        ROI_TOP_Y=config.TRACK_ROI_TOP_Y,
        ROI_BOTTOM_Y=config.TRACK_ROI_BOTTOM_Y,
        ROI_TOP_LEFT=0.,
        ROI_TOP_RIGHT=1.,
        ROI_BOTTOM_LEFT=0.,
        ROI_BOTTOM_RIGHT=1.,
        TOPHAT_KERNEL=config.TRACK_TOPHAT_KERNEL,
        LANE_MAX_SATURATION=config.TRACK_MAX_SATURATION,
        LANE_ESTIMATE_MAX_AGE_S=config.TRACK_ESTIMATE_MAX_AGE_S,
        TRACK_SMOOTH_TURN=smooth_turn,
    )
    return SimpleNamespace(**settings)


class TrackLaneDetector:
    """Adapt the far/near tape tracker to the same LaneResult as the default detector."""

    def __init__(self, cfg=None, clock=time.monotonic):
        self.cfg = cfg if cfg is not None else track_lane_config()
        self._clock = clock
        c = self.cfg
        if (c.CAM_WIDTH, c.CAM_HEIGHT) != (640, 480):
            raise ValueError("The track camera calibration requires 640 x 480 images")
        self.geometry = BirdEyeReview(c, c.TRACK_WARP_CORNERS, look_y=c.TRACK_LOOK_Y,
                                      span=c.TRACK_WARP_SPAN, width=c.TRACK_WARP_WIDTH,
                                      scene_bottom=int(c.CAM_HEIGHT * c.TRACK_SCENE_BOTTOM_Y))
        if not c.TRACK_LOOK_Y < c.TRACK_CONFIRM_Y < self.geometry.roi_bottom - 12:
            raise ValueError("The near check must be below the look-ahead row and inside the lane crop")
        self.confirm_bev_y = self.geometry.project_camera_row(c.TRACK_CONFIRM_Y)
        self._tracker = self._new_tracker()
        self._stamp = None
        self._cached = None
        self.status = "STOP"
        self.reason = "waiting for a fresh camera image"

    def _new_tracker(self):
        return LaneStateReview(self.cfg.LANE_ESTIMATE_MAX_AGE_S, self.geometry.width,
                               self.geometry.centre, pairs_to_lock=self.cfg.LANE_MODEL_MIN_PAIRS,
                               learn_width=getattr(self.cfg, 'TRACK_SMOOTH_TURN', False))

    def _make_overlay(self, frame, selected=None, midpoint=None):
        overlay = frame.copy()
        width, height = self.geometry.image_size
        for row, color in ((self.geometry.roi_top, (105, 153, 113)),
                           (self.geometry.roi_bottom, (105, 153, 113)),
                           (self.cfg.TRACK_LOOK_Y, (47, 180, 255)),
                           (self.cfg.TRACK_CONFIRM_Y, (210, 174, 85))):
            cv2.line(overlay, (0, row), (width - 1, row), color, 1)
        if selected is not None:
            for tape, color in ((selected.left, (50, 155, 255)), (selected.right, (255, 150, 65))):
                if tape is not None:
                    points = [(x, y) for y, x in sorted(tape.points.items())]
                    camera_points = np.rint(self.geometry.to_image(points)).astype(np.int32)
                    cv2.polylines(overlay, [camera_points], False, color, 2, cv2.LINE_AA)
        if midpoint is not None:
            cv2.circle(overlay, (round(midpoint), self.cfg.TRACK_LOOK_Y), 5, (153, 250, 153), -1)
        cv2.putText(overlay, f"TRACK {self.status} | {self.reason}", (8, height - 16),
                    cv2.FONT_HERSHEY_SIMPLEX, .48, (239, 243, 239), 1, cv2.LINE_AA)
        return overlay

    def _stopped(self, frame, reason):
        self.status, self.reason = "STOP", reason
        return LaneResult(0., 0., frame.shape[1] / 2, False, False,
                          self._make_overlay(frame))

    def process(self, frame, frame_time=None):
        stamp = self._clock() if frame_time is None else frame_time
        if (not math.isfinite(stamp) or stamp < 0 or
                (self._stamp is not None and stamp < self._stamp)):
            self._tracker = self._new_tracker()
            self._stamp = self._cached = None
            return self._stopped(frame, "invalid camera timestamp")
        if self._stamp is not None and stamp == self._stamp:
            # Avoid counting a repeated sensor exposure as a new measured pair.
            # The runner independently checks how old that exposure is.
            return replace(self._cached, overlay=self._cached.overlay.copy())
        selected = self._tracker.update(self.geometry.inspect(frame), stamp,
                                        confirm_y=self.confirm_bev_y)
        self.status, self.reason = selected.state, selected.reason
        left = selected.left.x if selected.left is not None else selected.guess_x
        right = selected.right.x if selected.right is not None else selected.guess_x
        estimated = selected.state == "SINGLE_EDGE"
        usable = selected.state in ("PAIR", "SINGLE_EDGE")
        age = selected.pair_age_s if estimated else 0.
        midpoint = None
        if usable:
            point = ((left + right) / 2, self.geometry.anchor_y)
            midpoint = float(self.geometry.to_image([point])[0, 0])
            if not math.isfinite(midpoint) or not 0 <= midpoint < self.geometry.image_size[0]:
                self._tracker = self._new_tracker()
                self._cached = self._stopped(frame, "lane centre outside the camera")
                self._stamp = stamp
                return replace(self._cached, overlay=self._cached.overlay.copy())
        if midpoint is None:
            centre, confidence = frame.shape[1] / 2, 0.
        else:
            centre = midpoint
            confidence = .85 - .10 * age / self.cfg.LANE_ESTIMATE_MAX_AGE_S if estimated else 1.
        half_width = frame.shape[1] / 2
        overlay = self._make_overlay(frame, selected, midpoint)
        self._cached = LaneResult(
            (centre - half_width) / half_width, confidence, centre,
            selected.left is not None, selected.right is not None, overlay,
            estimated, age,
        )
        self._stamp = stamp
        return replace(self._cached, overlay=overlay.copy())
