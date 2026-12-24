"""Replay one 640 x 360 recorded video on CPU. No motor or camera access."""
import argparse
import csv
import math
import os
from pathlib import Path

os.environ["CUDA_VISIBLE_DEVICES"] = "-1"
os.environ["OPENCV_OPENCL_RUNTIME"] = "disabled"
import cv2
from fusion import combine
from perception.turn_preview import TurnPreview
from perception.unet_tape import BirdEyeUnet


class Hybrid:
    def __init__(self, weights, *, crop=False):
        args = dict(full_width=True, bend_profile="look-ahead", cropped_replay=crop)
        self.lane = TurnPreview(method="unet-wide", unet=BirdEyeUnet(weights), **args)
        self.windows = TurnPreview(method="sliding-window", **args)

    def reset(self):
        self.lane.reset()
        self.windows.reset()

    def process(self, image, stamp):
        left = self.lane.process(image, stamp)
        right = self.windows.process(image, stamp)
        return combine(left.label, right.label), left, right


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("weights", type=Path)
    parser.add_argument("output", type=Path, help="new CSV path")
    opts = parser.parse_args()
    if not opts.video.is_file():
        parser.error("Video must be a local file")
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    detector = Hybrid(opts.weights)
    cap = cv2.VideoCapture(str(opts.video))
    try:
        fps = cap.get(cv2.CAP_PROP_FPS)
        if not cap.isOpened() or not math.isfinite(fps) or fps <= 0:
            parser.error("An openable constant-rate video with valid FPS is required")
        ok, image = cap.read()
        if not ok or image.shape != (360, 640, 3):
            parser.error("Expected a 640 x 360 full-width recording")
        with opts.output.open("x", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["frame", "seconds", "unet", "windows", "combined", "lane_state"])
            n = 0
            while ok:
                vote, u, w = detector.process(image, n / fps)
                writer.writerow([n, n / fps, u.label, w.label, vote, u.lane.state])
                n += 1
                ok, image = cap.read()
    finally:
        cap.release()


if __name__ == "__main__":
    main()
