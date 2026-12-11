"""Camera and white-tape settings used by the 10 December 2026 replay."""

CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_FPS = 30

# ----------------------------------------------------------------------------
# Lane detection
# ----------------------------------------------------------------------------
# ROI is a trapezoid expressed as fractions of the frame (0..1).
# (top_y is where the road starts; narrower at top like a real road ahead.)
ROI_TOP_Y = 0.40               # Retain enough right-tape length after camera adjustment.
ROI_TOP_LEFT = 0.15
ROI_TOP_RIGHT = 0.95
ROI_BOTTOM_Y = 0.80            # Exclude the car body/cable visible below the road.
ROI_BOTTOM_LEFT = 0.00
ROI_BOTTOM_RIGHT = 1.00

# White-tape extraction.
# The track is a dark glossy mat with thin white tape, on a wood floor, under
# uneven light with glare. The robust trick is WHITE TOP-HAT morphology: it
# keeps bright structures THINNER than the kernel (the tape) and removes large
# bright areas (wood floor, big glare, windows) and gradual lighting. CLAHE
# normalizes contrast first so it works in both dim and bright frames.
USE_TOPHAT = True
CLAHE_CLIP = 2.5               # contrast-limited equalization strength
TOPHAT_KERNEL = 31             # px; must be LARGER than the tape width so tape
                               #   survives the top-hat. Tape ~15-25px at 640w.
TOPHAT_MIN = 28                # min top-hat intensity to count as tape; guards
                               #   against low-contrast wood grain (raise to
                               #   reject more, lower to catch dimmer tape).
BRIGHT_MIN = 135               # tape is genuinely bright white; a pixel must be
                               #   at least this bright (0-255 L) AND pass the
                               #   top-hat. This is what rejects mid-gray wood
                               #   grain, whose streaks are thin but not white.
LANE_MAX_SATURATION = None    # optional HSV 0..255 white-tape filter; None disables
MAX_TAPE_COVERAGE = 0.26       # if the tape mask fills more than this fraction
                               #   of the ROI, it's glare/wood, not tape -> the
                               #   detector drops confidence instead of lying.
MIN_SEG_SUPPORT = 70           # a lane side needs at least this many pixels of
                               #   total line length; scattered short wood-grain
                               #   segments can't reach it, so they're rejected.
# On-track test. The track is a DARK mat carrying BRIGHT tape, so the ROI's
# median sits far below its bright peak. Bare wood/floor is uniformly mid-toned,
# so its median sits close to its peak.
#
# We compare median/p95 as a RATIO rather than an absolute brightness, because a
# ratio is invariant to overall exposure - a camera with auto-exposure, or a
# brighter room, scales both numbers together. (An absolute threshold silently
# breaks the moment the scene brightens; the simulator caught exactly that.)
#
# Measured:  real lanes 0.295-0.427 | real wood 0.714-0.902
#            simulated lanes (dim/normal/bright/glare) 0.283-0.443
MAT_DARK_RATIO_MAX = 0.60      # above this => not on the mat => reject

# Legacy fixed-Otsu path (used only if USE_TOPHAT = False).
LANE_L_BIAS = 0                # added to the Otsu threshold; +brighter-only

# Hough parameters.
HOUGH_THRESHOLD = 42
HOUGH_MIN_LINE = 35
HOUGH_MAX_GAP = 20
MIN_ABS_SLOPE = 0.40           # drop near-horizontal segments (noise/cross lines)

# Exponential smoothing on the measured lane centre (0..1, higher = smoother).
LANE_SMOOTHING = 0.6

# How many consecutive frames without a confident lane before we call it lost.
LANE_LOST_FRAMES = 10
LANE_MIN_CONFIDENCE = 0.75    # One visible edge (0.5) is insufficient to drive.
LANE_MODEL_MIN_PAIRS = 5     # Measured pairs needed before estimating a missing edge.
LANE_ESTIMATE_MAX_AGE_S = 0.50  # Age of last measured pair; estimates never refresh it.
LANE_MODEL_MIN_WIDTH = 0.25  # Plausible projected width, fraction of image width.
LANE_MODEL_MAX_WIDTH = 1.25
LANE_MODEL_MAX_SHIFT = 0.12  # Reject a visible edge that jumps away from the model.
LANE_MODEL_MAX_WIDTH_CHANGE = 0.15
LANE_ESTIMATE_MAX_CMD = 28   # Lower motor command ceiling while using one edge.

# Explicit track profile for the saved 640 x 480 camera pose.
TRACK_ROI_TOP_Y = 0.35
TRACK_ROI_BOTTOM_Y = 0.85
TRACK_SCENE_BOTTOM_Y = 0.80     # Keep the tested scene check while extending tape search.
TRACK_LOOK_Y = 210
TRACK_CONFIRM_Y = 285
TRACK_ESTIMATE_MAX_AGE_S = 2.5
TRACK_SMOOTH_TURN_RESPONSE_S = 0.24  # Time constant for the optional forward steer filter.
TRACK_TOPHAT_KERNEL = 51
TRACK_MAX_SATURATION = 55
# Tape centres from the first straight image, in TL, TR, BR, BL order.
# This warp is specific to this mount and is not a metric calibration.
TRACK_WARP_CORNERS = ((180.5, 180.), (464., 180.), (572., 376.), (45., 376.))
TRACK_WARP_WIDTH = 160
TRACK_WARP_SPAN = 256
