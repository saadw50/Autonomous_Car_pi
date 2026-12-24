"""Search eight bands in the bird's-eye tape mask and verify image support."""

from __future__ import annotations

import numpy as np

from perception.ipm_lane_review import Observation, project_tape_mask, trace_tape


WINDOW_COUNT = 8
WINDOW_HALF_WIDTH = 26
MIN_WINDOW_PIXELS = 15


def fit_sliding_windows(mask, expected_width):
    """Return two quadratic proposals in normalized bird's-eye row coordinates."""
    height, width = mask.shape
    ys, xs = np.nonzero(mask)
    histogram = np.count_nonzero(mask[height // 2:height - 3], axis=0)
    histogram = np.convolve(histogram, np.ones(9) / 9., mode='same')
    fits = []
    for start, stop in ((0, width // 2), (width // 2, width)):
        half = histogram[start:stop]
        if half.max(initial=0) < 2:
            return None
        centre = float(start + np.argmax(half))
        points = []
        for band in range(WINDOW_COUNT):
            top = (WINDOW_COUNT - band - 1) * height // WINDOW_COUNT
            bottom = (WINDOW_COUNT - band) * height // WINDOW_COUNT
            inside = (ys >= top) & (ys < bottom) & (np.abs(xs - centre) <= WINDOW_HALF_WIDTH)
            if np.count_nonzero(inside) >= MIN_WINDOW_PIXELS:
                centre = float(np.median(xs[inside]))
                points.append((float(np.median(ys[inside])), centre))
        if len(points) < 4:
            return None
        rows, centers = np.asarray(points).T
        if np.ptp(rows) < .35 * height:
            return None
        normalized = rows / height
        curve = np.polyfit(normalized, centers, 2)
        error = np.sqrt(np.mean((np.polyval(curve, normalized) - centers) ** 2))
        if not np.isfinite(curve).all() or error > 16:
            return None
        fits.append(curve)
    shared = np.linspace(.2, .8, 5)
    gap = np.polyval(fits[1], shared) - np.polyval(fits[0], shared)
    if np.any(gap < .6 * expected_width) or np.any(gap > 1.4 * expected_width):
        return None
    return fits


def inspect_sliding_windows(image, geometry, *, source_tape=None):
    """Trace observed tape pixels along the proposals, with gaps left missing."""
    mask, coverage, dark_ratio = project_tape_mask(geometry, image, source_tape=source_tape)
    if mask is None:
        return Observation([], False, 0, coverage, dark_ratio)
    mask[~geometry.visible] = 0
    fits = fit_sliding_windows(mask, geometry.width)
    if fits is None:
        return Observation([], True, 0, coverage, dark_ratio)

    height, width = mask.shape
    rows = np.arange(height) / height
    columns = np.arange(width)[None, :]
    near_left = np.abs(columns - np.polyval(fits[0], rows)[:, None]) <= WINDOW_HALF_WIDTH
    near_right = np.abs(columns - np.polyval(fits[1], rows)[:, None]) <= WINDOW_HALF_WIDTH
    mask[~(near_left | near_right)] = 0
    tapes, far_only = trace_tape(mask, geometry.visible, geometry.anchor_y, geometry.width)
    return Observation(tapes, True, far_only, coverage, dark_ratio)
