"""Conventional tape mask, without the steering controller."""
import cv2
import numpy as np


class LaneDetector:
    def __init__(self, cfg):
        self.cfg = cfg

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
