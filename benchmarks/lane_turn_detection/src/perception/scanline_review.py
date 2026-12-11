"""Offline scanline experiment: propose visible boundary pairs at look-ahead rows.

This is not used by the driving loop. White markings and reflections can look
alike; a proposed pair is not proof of lane position, curve clearance or safety.
"""
from __future__ import annotations

from dataclasses import dataclass
import cv2
import numpy as np

try:
    import config
except ImportError:
    from .. import config
from perception.lane import LaneDetector


@dataclass
class ScanlineResult:
    valid: bool
    row: int | None
    left_x: float | None
    right_x: float | None
    centre_x: float | None
    reason: str
    overlay: np.ndarray


class ScanlineReview:
    """Use local connected bright runs in three short horizontal image strips."""
    def __init__(self, cfg=config):
        self.cfg = cfg
        self.base = LaneDetector(cfg)

    @staticmethod
    def _runs(mask, y):
        h,w = mask.shape
        # Require support at several neighboring rows. Closing fills gaps between
        # the edges of a thick tape without filling broad glare blobs.
        strip = mask[max(0,y-4):min(h,y+5),:]
        present = (np.count_nonzero(strip,axis=0) >= 3).astype(np.uint8)*255
        present = cv2.morphologyEx(present.reshape(1,-1), cv2.MORPH_CLOSE,
                                   np.ones((1,9),np.uint8)).reshape(-1)>0
        transitions = np.diff(np.r_[False,present,False].astype(np.int8))
        starts, stops = np.flatnonzero(transitions == 1), np.flatnonzero(transitions == -1)
        return [(float((a+b-1)/2),int(b-a)) for a,b in zip(starts,stops)
                if 3 <= b-a <= .12*w]

    def process(self, frame):
        h,w=frame.shape[:2]
        binary=self.base._mask_tape(frame)
        roi=np.zeros((h,w),np.uint8)
        cv2.fillPoly(roi,self.base._roi_poly(w,h),255)
        mask=cv2.bitwise_and(binary,roi)
        values=cv2.cvtColor(frame,cv2.COLOR_BGR2LAB)[:,:,0][roi>0]
        coverage=np.count_nonzero(mask)/max(1,np.count_nonzero(roi))
        dark_ratio=float(np.median(values))/max(1.,float(np.percentile(values,95)))
        valid_scene=(coverage<=self.cfg.MAX_TAPE_COVERAGE and dark_ratio<=self.cfg.MAT_DARK_RATIO_MAX)
        overlay=frame.copy()
        cv2.polylines(overlay,self.base._roi_poly(w,h),True,(80,160,80),1)
        chosen=None
        if valid_scene:
            # Prefer the closest available common row. No line is extrapolated
            # outside the camera view, and both runs must be currently visible.
            for fraction in (.60,.55,.50,.45):
                y=int(fraction*h)
                if not int(self.cfg.ROI_TOP_Y*h)+8 <= y < int(self.cfg.ROI_BOTTOM_Y*h)-8:
                    continue
                runs=self._runs(mask,y)
                left=[x for x,_ in runs if x < w/2-4]
                right=[x for x,_ in runs if x > w/2+4]
                if not left or not right:
                    continue
                lx,rx=max(left),min(right)
                if not .20*w <= rx-lx <= .95*w:
                    continue
                # A clipped edge can make its observed midpoint badly biased.
                if lx < .02*w or rx > .98*w:
                    continue
                # Both markings must be locally supported above and below the
                # chosen row, to reject an isolated horizontal reflection.
                adjacent=[self._runs(mask,y+dy) for dy in (-12,12)]
                if not all(any(abs(x-lx)<.06*w for x,_ in s) and
                           any(abs(x-rx)<.06*w for x,_ in s) for s in adjacent):
                    continue
                chosen=(y,lx,rx)
                break
        if chosen is None:
            cv2.putText(overlay,'SCANLINE: NO TRUSTED PROPOSAL',(8,22),
                        cv2.FONT_HERSHEY_SIMPLEX,.52,(0,0,255),1)
            return ScanlineResult(False,None,None,None,None,'no supported visible pair',overlay)
        y,lx,rx=chosen
        centre=(lx+rx)/2
        cv2.line(overlay,(0,y),(w-1,y),(90,140,90),1)
        for x in (lx,rx):cv2.circle(overlay,(int(x),y),5,(0,180,255),-1)
        cv2.circle(overlay,(int(centre),y),7,(255,0,255),-1)
        cv2.putText(overlay,'SCANLINE PROPOSAL ONLY',(8,22),
                    cv2.FONT_HERSHEY_SIMPLEX,.52,(255,0,255),1)
        return ScanlineResult(True,y,lx,rx,centre,'visible pair proposal',overlay)
