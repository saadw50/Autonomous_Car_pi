"""White-tape segmentation in the IMX708 full-width ground projection."""

from pathlib import Path

import cv2
import numpy as np

from perception.camera import IMX708_FULL_VIEW_SIZE


MODEL = Path(__file__).resolve().parents[1] / 'models' / 'unet_bird_wide.onnx'
INPUT_SIZE = (288, 160)


class BirdEyeUnet:
    """One OpenCV CPU network per inference thread. Output is in camera coordinates."""

    def __init__(self, path=MODEL, input_size=INPUT_SIZE):
        if not Path(path).is_file():
            raise FileNotFoundError(f'Missing bird\'s-eye U-Net model at {path}')
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.input_size = input_size

    def predict(self, frame, geometry):
        if geometry.image_size != IMX708_FULL_VIEW_SIZE or frame.shape != (360, 640, 3):
            raise ValueError('Use a calibrated 640 x 360 full-width BGR image')
        bird = geometry.warp(frame)
        bird[~geometry.visible] = 0
        resized = cv2.resize(bird, self.input_size, interpolation=cv2.INTER_AREA)
        self.net.setInput(cv2.dnn.blobFromImage(resized, 1. / 255., swapRB=True))
        logits = self.net.forward()
        width, height = self.input_size
        if logits.shape != (1, 1, height, width) or not np.isfinite(logits).all():
            raise ValueError('Bad U-Net output, cannot locate tape')
        # Resize the probabilities before thresholding, as in the original replay.
        probability = 1. / (1. + np.exp(-np.clip(logits[0, 0], -70., 70.)))
        projected = cv2.resize(probability, geometry.size, interpolation=cv2.INTER_LINEAR)
        projected[~geometry.visible] = 0.
        camera = cv2.warpPerspective(projected, geometry.inverse, geometry.image_size)
        return np.where(geometry.camera_visible & (camera >= .5), 255, 0).astype(np.uint8)
