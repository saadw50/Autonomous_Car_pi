"""Display white-tape lanes and bend direction from saved footage or a camera."""

from __future__ import annotations

import argparse
from collections import Counter
import csv
from contextlib import closing
import json
from pathlib import Path
import time

import cv2
import numpy as np

from perception.camera import Camera
from perception.turn_preview import TurnPreview, TurnPreviewFrame
from tools.compare_lane_detectors import load_images, load_video
from tools.review_ipm_tracking import read_times


LEFT = (81, 161, 255)
RIGHT = (248, 183, 60)
CENTRE = (142, 246, 145)
ESTIMATED = (66, 234, 247)
FOREGROUND = (243, 246, 248)
MUTED = (166, 180, 192)
WINDOW_TITLE = 'Lane and bend preview'


def draw_path(camera, bird_eye, geometry, points, colour):
    for panel, xy in ((camera, geometry.to_image(points)), (bird_eye, points)):
        cv2.polylines(panel, [np.rint(xy).astype(np.int32)], False, colour, 2, cv2.LINE_AA)


def draw_preview(image, geometry, result: TurnPreviewFrame, *, source='Camera preview'):
    camera = image.copy()
    bird_eye = geometry.warp(image)
    bird_eye[~geometry.visible] = (32, 27, 24)
    lane, fit = result.lane, result.curve
    for tape, colour in ((lane.left, LEFT), (lane.right, RIGHT)):
        if tape is not None:
            points = np.array([(x, y) for y, x in sorted(tape.points.items())])
            draw_path(camera, bird_eye, geometry, points, colour)
    if fit is not None:
        draw_path(camera, bird_eye, geometry, (fit.left + fit.right) / 2, CENTRE)
    if lane.guess_x is not None:
        tape = lane.left if lane.left is not None else lane.right
        shift = lane.guess_x - tape.x
        points = [(x + shift, y) for y, x in sorted(tape.points.items())
                  if abs(y - geometry.anchor_y) <= 60]
        for i in range(0, len(points) - 1, 2):
            draw_path(camera, bird_eye, geometry, np.array(points[i:i + 2]), ESTIMATED)

    canvas = np.full((590, 1180, 3), (27, 23, 20), np.uint8)
    canvas[60:540, 12:652] = camera
    canvas[60:380, 656:1168] = bird_eye
    labels = {'LEFT': 'LEFT BEND', 'RIGHT': 'RIGHT BEND', 'STRAIGHT': 'STRAIGHT', 'UNCLEAR': 'UNCLEAR'}
    title = labels[result.label]
    status = 'No confirmed tape pair'
    if lane.left is not None and lane.right is not None:
        status = 'Both tapes observed'
    elif lane.guess_x is not None:
        status = f'One tape estimated ({lane.pair_age_s:.2f} s since pair)'

    def text(phrase, x, y, scale, colour):
        cv2.putText(canvas, phrase, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 1, cv2.LINE_AA)

    text(source, 12, 38, .73, FOREGROUND)
    text("Bird's-eye view", 656, 38, .73, FOREGROUND)
    text(title, 656, 433, 1.38, ESTIMATED if result.label == 'UNCLEAR' else CENTRE)
    text(status, 656, 469, .62, FOREGROUND)
    if fit is not None:
        text(f'Projected heading change {fit.heading_change:+.1f} deg', 656, 497, .52, MUTED)
    elif lane.guess_x is None:
        text(lane.reason, 656, 497, .52, MUTED)
    text('Observed tapes', 12, 572, .55, LEFT)
    text('and', 147, 572, .55, MUTED)
    text('centre fit', 180, 572, .55, CENTRE)
    text('Dashed yellow = missing tape estimate', 656, 572, .55, ESTIMATED)
    return canvas


def saved_frames(args):
    if args.video:
        yield from load_video(args.video)
    elif args.timestamps:
        frames = list(load_images(args.images))
        for (name, image, _), stamp in zip(frames, read_times(args.timestamps, frames), strict=True):
            yield name, image, stamp
    else:
        yield from load_images(args.images)


def live_frames(source, seconds):
    with Camera(source=int(source) if source.isdigit() else source) as camera:
        if source == 'picamera2' and camera.backend != 'picamera2':
            raise RuntimeError('The Pi camera is unavailable')
        end = None if seconds is None else time.monotonic() + seconds
        last_stamp = -1.
        index = 0
        while end is None or time.monotonic() < end:
            image = camera.read()
            if image is None:
                raise RuntimeError('Camera stopped returning frames')
            stamp = camera.last_frame_mono
            if stamp > last_stamp:
                yield f'{index:06}', image, stamp
                last_stamp = stamp
                index += 1


def run(args):
    calibration = json.loads(args.calibration.read_text(encoding='utf-8')) if args.calibration else None
    independent = args.images is not None and args.timestamps is None
    detector = TurnPreview(calibration, confirmation_frames=1 if independent else 3)
    source = ('Live camera' if args.camera else 'Saved video' if args.video else 'Saved camera frames')
    if args.out:
        args.out.mkdir(parents=True, exist_ok=False)
    data = []
    prev_time = None
    stream = live_frames(args.camera, args.seconds) if args.camera else saved_frames(args)
    try:
        with closing(stream):
            for index, (name, image, stamp) in enumerate(stream):
                if independent:
                    detector = TurnPreview(calibration, confirmation_frames=1)
                    stamp = 0.
                start = time.perf_counter()
                result = detector.process(image, stamp)
                ms = (time.perf_counter() - start) * 1000
                lane = result.lane
                data.append({'frame': index, 'file': name, 'source_time_s': stamp,
                             'left_observed': lane.left is not None, 'right_observed': lane.right is not None,
                             'estimated': lane.guess_x is not None, 'estimate_age_s': lane.pair_age_s,
                             'label': result.label, 'lane_status': lane.state, 'lane_detail': lane.reason,
                             'candidate': result.curve.label if result.curve is not None else 'UNCLEAR',
                             'heading_change_bev_deg': round(result.curve.heading_change, 2) if result.curve else None,
                             'detector_ms': round(ms, 3)})
                save_image = args.out is not None and index % args.overlay_every == 0
                if args.show or save_image:
                    panel = draw_preview(image, detector.geometry, result, source=source)
                    if save_image and not cv2.imwrite(str(args.out / f'frame_{index:05}.jpg'), panel):
                        raise OSError('Failed to save the preview image')
                    if args.show:
                        cv2.imshow(WINDOW_TITLE, panel)
                        delay = 1 if args.camera else 180 if independent else 40
                        if not args.camera and not independent and prev_time is not None:
                            delay = max(1, min(250, round((stamp - prev_time) * 1000)))
                        if cv2.waitKey(delay) & 0xFF in (ord('q'), 27):
                            break
                prev_time = stamp
    except KeyboardInterrupt:
        pass
    finally:
        if args.show:
            cv2.destroyAllWindows()
    if not data:
        raise ValueError('The preview received no frames')
    summary = {'frames': len(data), 'labels': dict(Counter(row['label'] for row in data)),
               'lane_states': dict(Counter(row['lane_status'] for row in data)),
               'confirmation_frames': 1 if independent else 3,
               'median_detector_ms': round(float(np.median([row['detector_ms'] for row in data])), 2)}
    if args.out:
        with (args.out / 'frames.csv').open('w', encoding='utf-8', newline='') as file:
            writer = csv.DictWriter(file, fieldnames=list(data[0]))
            writer.writeheader()
            writer.writerows(data)
        (args.out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(summary, indent=2))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--video', type=Path, help='raw 640 x 480 AVI or MP4')
    inputs.add_argument('--images', type=Path, help='directory of raw 640 x 480 frames')
    inputs.add_argument('--camera', help='picamera2 or a camera index')
    parser.add_argument('--timestamps', type=Path, help='matching recorder CSV or capture.json for --images')
    parser.add_argument('--calibration', type=Path, help='four-point JSON for the current camera mount')
    parser.add_argument('--seconds', type=float, help='optional live capture duration')
    parser.add_argument('--out', type=Path, help='new folder for the results and images')
    parser.add_argument('--overlay-every', type=int, default=1, help='save every Nth annotated image')
    parser.add_argument('--show', action='store_true', help='open a preview window, Q or Esc to exit')
    args = parser.parse_args(argv)
    if args.camera is not None and args.camera != 'picamera2' and not args.camera.isdigit():
        parser.error('--camera must be picamera2 or a nonnegative integer camera index')
    if args.timestamps and args.images is None:
        parser.error('--timestamps applies to --images')
    if args.seconds is not None and (not args.camera or not np.isfinite(args.seconds) or args.seconds <= 0):
        parser.error('--seconds requires a live camera and a positive duration')
    if args.overlay_every < 1 or not (args.show or args.out):
        parser.error('choose --show or --out and use a positive --overlay-every')
    cv2.setNumThreads(1)
    run(args)


if __name__ == '__main__':
    main()
