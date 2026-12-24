"""IMX708 geometry only."""

IMX708_FULL_CROP = (0, 0, 4608, 2592)
IMX708_FULL_MODE = (2304, 1296)
IMX708_FULL_VIEW_SIZE = (640, 360)
IMX708_CROPPED_SENSOR_RECT = (1152, 432, 2304, 1728)
IMX708_CROPPED_VIEW_RECT = tuple(
    round(value * output / sensor)
    for value, output, sensor in zip(
        IMX708_CROPPED_SENSOR_RECT, IMX708_FULL_VIEW_SIZE * 2, IMX708_FULL_CROP[2:] * 2, strict=True)
)
