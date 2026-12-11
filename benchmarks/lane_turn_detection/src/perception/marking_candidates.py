"""Visualise multiple possible bright track markings for offline review.

Candidates are geometry hypotheses, not validated lanes or motor commands.
The current real-time lane detector and obstacle interfaces are not modified.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np

try:
    import config
except ImportError:
    from .. import config
from perception.lane import LaneDetector


@dataclass(frozen=True)
class MarkingCandidate:
    bottom_x: float
    top_x: float
    support_px: float
    segment_count: int


class MarkingCandidates:
    """Group Hough segments by projected position and orientation.

    Nearby edges are grouped when their geometry is similar; tape edges may
    still appear more than once, or distinct nearby lines may be merged.
    Reflections may also produce a hypothesis; these are not trusted lanes.
    """
    def __init__(self, cfg=config):
        self.cfg = cfg
        self.base = LaneDetector(cfg)

    def process(self, frame):
        h, w = frame.shape[:2]
        c = self.cfg
        bottom = min(h - 1, max(0, int(c.ROI_BOTTOM_Y * h) - 1))
        top = max(0, min(bottom - 1, int(c.ROI_TOP_Y * h)))
        binary = self.base._roi(self.base._mask_tape(frame))
        edges = cv2.Canny(binary, 50, 150)
        lines = cv2.HoughLinesP(edges, 1, np.pi/180, c.HOUGH_THRESHOLD,
                                minLineLength=c.HOUGH_MIN_LINE,
                                maxLineGap=c.HOUGH_MAX_GAP)
        segments = []
        if lines is not None:
            for x1, y1, x2, y2 in np.asarray(lines).reshape(-1, 4):
                dy = float(y2-y1)
                dx = float(x2-x1)
                if abs(dy) < 1 or abs(dx/dy) > 1/c.MIN_ABS_SLOPE:
                    continue
                length = math.hypot(dx, dy)
                slope = dx/dy
                x_bottom = float(x1 + slope*(bottom-y1))
                x_top = float(x1 + slope*(top-y1))
                if not (-.30*w <= x_bottom <= 1.30*w and -.50*w <= x_top <= 1.50*w):
                    continue
                segments.append((x_bottom, x_top, length, (int(x1),int(y1),int(x2),int(y2))))
        # Group compatible near- and far-projected positions; this avoids merging
        # intersecting boundaries that happen to share a bottom x position.
        groups = []
        for item in sorted(segments, key=lambda s: s[2], reverse=True):
            x_b, x_t, weight, _ = item
            candidates = []
            for idx, group in enumerate(groups):
                weights = np.array([part[2] for part in group])
                mean_b = float(np.average([part[0] for part in group],weights=weights))
                mean_t = float(np.average([part[1] for part in group],weights=weights))
                if abs(x_b-mean_b) <= .07*w and abs(x_t-mean_t) <= .08*w:
                    candidates.append((abs(x_b-mean_b)+abs(x_t-mean_t),idx))
            if candidates:
                groups[min(candidates)[1]].append(item)
            else:
                groups.append([item])
        result = []
        for group in groups:
            weights = np.array([item[2] for item in group])
            if weights.sum() < c.MIN_SEG_SUPPORT:
                continue
            result.append(MarkingCandidate(
                bottom_x=float(np.average([item[0] for item in group],weights=weights)),
                top_x=float(np.average([item[1] for item in group],weights=weights)),
                support_px=float(weights.sum()),segment_count=len(group)))
        result.sort(key=lambda candidate:candidate.bottom_x)
        overlay = frame.copy()
        cv2.polylines(overlay,self.base._roi_poly(w,h),True,(80,160,80),1)
        for idx, candidate in enumerate(result, 1):
            # Draw only within the displayed image; projections may lie beyond it.
            p1=(int(np.clip(candidate.bottom_x,-w,2*w)),bottom)
            p2=(int(np.clip(candidate.top_x,-w,2*w)),top)
            cv2.line(overlay,p1,p2,(0,180,255),2)
            xpos=int(np.clip(candidate.bottom_x,10,w-25))
            cv2.putText(overlay,str(idx),(xpos,bottom-5),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,180,255),2)
        cv2.putText(overlay,'CANDIDATES ONLY - NOT VERIFIED LANES',(8,22),
                    cv2.FONT_HERSHEY_SIMPLEX,.5,(0,180,255),1)
        return result, overlay
