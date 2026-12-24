"""Recognize a bend ahead of the rows used to associate the near lane."""

from dataclasses import dataclass
from math import hypot

import cv2
import numpy as np

from perception.ipm_lane_review import trace_tape_runs


FAR_CAMERA_ROW = 83
FORWARD_MARGIN = 710
WARP_SCALE = .55
ROW_STEP = 7


@dataclass(frozen=True)
class LookAheadBend:
    label: str
    heading_change: float
    tapes: tuple[np.ndarray, np.ndarray]


class LookAheadBends:
    """Follow both measured tape boundaries beyond the main bird's-eye canvas."""

    def __init__(self, geometry):
        self.width = geometry.width * WARP_SCALE
        self.centre = geometry.centre * WARP_SCALE
        self.anchor = (geometry.anchor_y + FORWARD_MARGIN) * WARP_SCALE
        self.size = (round(geometry.size[0] * WARP_SCALE),
                     round((geometry.size[1] + FORWARD_MARGIN) * WARP_SCALE))
        extension = np.array([[WARP_SCALE, 0, 0], [0, WARP_SCALE, FORWARD_MARGIN * WARP_SCALE], [0, 0, 1]])
        self.matrix = extension @ geometry.matrix
        width, height = geometry.image_size
        field = np.zeros((height, width), np.uint8)
        field[FAR_CAMERA_ROW:geometry.roi_bottom, geometry.roi_left:geometry.roi_right] = 255
        self.field = field > 0
        self.visible = self._warp(field) > 0
        self.tophat_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))

    def _warp(self, image):
        return cv2.warpPerspective(image, self.matrix, self.size, flags=cv2.INTER_NEAREST)

    def inspect(self, frame, source_tape):
        light = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)[:, :, 0]
        saturation = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)[:, :, 1]
        contrast = cv2.morphologyEx(light, cv2.MORPH_TOPHAT, self.tophat_kernel)
        fine_tape = (contrast >= 18) & (light >= 158) & (saturation <= 64)
        tape = ((source_tape > 0) & (light >= 165)) | fine_tape
        warped = self._warp((tape & self.field).astype(np.uint8) * 255)
        rows = range(warped.shape[0] - 4, 3, -ROW_STEP)
        traces = trace_tape_runs(warped, self.visible, rows, max_width=.28 * self.width,
                                 max_gap=3 * ROW_STEP, lateral_slope=2.4, skip_crowded=True)
        nearby = [np.asarray(trace, dtype=float) for trace in traces
                  if trace[0][0] >= self.anchor + 30 and sum(y >= self.anchor - 28 for y, _ in trace) >= 6]
        pair = self._near_pair(nearby)
        if pair is None:
            return None

        left, right, left_line, right_line, top = pair
        tape_metrics = (self._departure(left, left_line, top), self._departure(right, right_line, top))
        bends = []
        for side, label in enumerate(('LEFT', 'RIGHT')):
            inner_shift, inner_angle = tape_metrics[side]
            outer_shift, outer_angle = tape_metrics[1 - side]
            direction_shift, opposite_shift = inner_shift[side], inner_shift[1 - side]
            if opposite_shift >= .38 and direction_shift < 1.35 * opposite_shift:
                continue
            outer_bends = outer_shift[side] >= .09 and outer_angle[side] >= 15 and direction_shift >= .008
            inner_bends = direction_shift >= .11 and inner_angle[side] >= 8 and outer_angle[side] >= 6
            if outer_bends or inner_bends:
                angle = max(inner_angle[side] if inner_bends else 0., outer_angle[side] if outer_bends else 0.)
                supporting_sides = (inner_bends, outer_bends) if side == 0 else (outer_bends, inner_bends)
                bends.append((label, -angle if side == 0 else angle, supporting_sides))
        if len(bends) != 1:
            return None

        label, heading_change, supporting_sides = bends[0]
        tapes = []
        for trace, supports_bend in zip((left, right), supporting_sides, strict=True):
            if not supports_bend:
                trace = trace[trace[:, 0] >= top - 5 * ROW_STEP]
            tapes.append(trace[:, ::-1] / WARP_SCALE - (0, FORWARD_MARGIN))
        return LookAheadBend(label, heading_change, (tapes[0], tapes[1]))

    def _near_pair(self, traces):
        best_score = float('inf')
        best_pair = None
        for i, first in enumerate(traces):
            for second in traces[i + 1:]:
                top = min(first[0, 0], second[0, 0])
                bottom = max(first[-1, 0], second[-1, 0], self.anchor - 12)
                if top - bottom < 6 * ROW_STEP:
                    continue
                rows = np.arange(top, bottom - 1, -ROW_STEP)
                first_x = np.interp(rows, first[::-1, 0], first[::-1, 1])
                second_x = np.interp(rows, second[::-1, 0], second[::-1, 1])
                left, right = first, second
                if np.median(first_x) > np.median(second_x):
                    left, right = right, left
                    first_x, second_x = second_x, first_x
                left_line, right_line = np.polyfit(rows, np.column_stack((first_x, second_x)), 1).T
                left_slope, right_slope = left_line[0], right_line[0]
                gap = (second_x - first_x) / hypot(1., (left_slope + right_slope) / 2)
                width = np.median(gap)
                if not .61 * self.width <= width <= 1.45 * self.width:
                    continue
                if np.mean((gap > .55 * self.width) & (gap < 1.52 * self.width)) < .8:
                    continue
                midpoint_error = abs(np.median((first_x + second_x) / 2) - self.centre)
                if midpoint_error > .65 * self.width:
                    continue
                if abs(np.degrees(np.arctan(left_slope) - np.arctan(right_slope))) > 33:
                    continue
                score = abs(width - self.width) + .65 * midpoint_error - .09 * (len(left) + len(right))
                if score < best_score:
                    best_score = score
                    best_pair = left, right, left_line, right_line, top
        return best_pair

    def _departure(self, trace, near_line, top):
        y, x = trace.T
        far = y < top - 5 * ROW_STEP
        changes = (x[far] - np.polyval(near_line, y[far])) / self.width
        shifts = (0., 0.)
        if len(changes) >= 3:
            smooth = np.convolve(changes, np.full(3, 1 / 3), 'valid')
            shifts = (max(0., -smooth.min()), max(0., smooth.max()))

        y_windows = np.lib.stride_tricks.sliding_window_view(y, 5)
        x_windows = np.lib.stride_tricks.sliding_window_view(x, 5)
        far_windows = y_windows.mean(axis=1) < top - 5 * ROW_STEP
        if not far_windows.any():
            return shifts, (0., 0.)
        y_windows, x_windows = y_windows[far_windows], x_windows[far_windows]
        y_centred = y_windows - y_windows.mean(axis=1, keepdims=True)
        slopes = np.sum(y_centred * x_windows, axis=1) / np.sum(y_centred ** 2, axis=1)
        angles = np.degrees(np.arctan(near_line[0]) - np.arctan(slopes))
        return shifts, (max(0., -angles.min()), max(0., angles.max()))
