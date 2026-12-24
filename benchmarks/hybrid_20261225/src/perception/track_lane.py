"""Replay calibration."""
from types import SimpleNamespace
import config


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
