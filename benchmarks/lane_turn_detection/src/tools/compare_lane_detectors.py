"""Compare lane overlays offline. Never opens a serial link or commands motors.

Examples (from the autocar directory):
  python -m tools.compare_lane_detectors --images ../Negative --out ../output/lane_compare/negative
  python -m tools.compare_lane_detectors --video path/to/track.mp4 --out ../output/lane_compare/video
"""
from __future__ import annotations

import argparse
import csv
import json
import time
from pathlib import Path
from types import SimpleNamespace
import cv2
import numpy as np

import config
from perception.lane import LaneDetector, lane_is_usable
from perception.sliding_window import SlidingWindowLaneDetector
from perception.marking_candidates import MarkingCandidates
from perception.scanline_review import ScanlineReview


def load_images(directory):
    extensions = {'.jpg', '.jpeg', '.png', '.bmp'}
    paths = sorted(p for p in Path(directory).iterdir() if p.is_file() and p.suffix.lower() in extensions)
    if not paths:
        raise ValueError('No supported images found')
    for path in paths:
        frame = cv2.imread(str(path))
        if frame is None:
            raise ValueError('Cannot read image ' + str(path))
        yield path.name, frame, None


def load_video(path):
    video = cv2.VideoCapture(str(path))
    if not video.isOpened():
        raise ValueError('Cannot open video: ' + str(path))
    fps = video.get(cv2.CAP_PROP_FPS)
    if not np.isfinite(fps) or not 1 <= fps <= 240:
        video.release()
        raise ValueError('Video has no reliable frame rate; provide a valid recorded video')
    try:
        index = 0
        while True:
            ok, frame = video.read()
            if not ok:
                break
            yield f'{index:06d}', frame, index / fps
            index += 1
    finally:
        video.release()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--images', help='directory of independent still images')
    inputs.add_argument('--video', help='sequential camera video; do not use annotated overlays as ground truth')
    parser.add_argument('--out', required=True, help='output folder')
    parser.add_argument('--overlay-every', type=int, default=20,
                        help='save one side-by-side image every N frames; 0 disables')
    parser.add_argument('--roi', choices=('current', 'wide', 'wide35'), default='current',
                        help='offline-only camera region; wide35 uses full width and top at 35%% of image height')
    parser.add_argument('--markings', action='store_true',
                        help='also show multiple unverified marking candidates, never motor commands')
    parser.add_argument('--scanline', action='store_true',
                        help='also show a visible-pair scanline proposal, offline review only')
    args = parser.parse_args(argv)
    if args.overlay_every < 0:
        parser.error('--overlay-every must be nonnegative')
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    cfg = SimpleNamespace(**{name:getattr(config,name) for name in dir(config) if name.isupper()})
    if args.roi in ('wide', 'wide35'):
        cfg.ROI_TOP_LEFT, cfg.ROI_TOP_RIGHT = 0., 1.
    if args.roi == 'wide35':
        cfg.ROI_TOP_Y = .35
    def create_detectors():
        return {'current': LaneDetector(cfg), 'sliding': SlidingWindowLaneDetector(cfg)}
    is_video = bool(args.video)
    source = load_video(args.video) if is_video else load_images(args.images)
    detectors = create_detectors()
    markings = MarkingCandidates(cfg) if args.markings else None
    scanline = ScanlineReview(cfg) if args.scanline else None
    scanline_count = 0
    counts = {k: {'frames': 0, 'both_observed_usable': 0, 'estimated_usable': 0,
                  'unusable': 0, 'process_ms': []} for k in detectors}
    rows = []
    for index, (name, frame, stamp) in enumerate(source):
        frame = cv2.resize(frame, (config.CAM_WIDTH, config.CAM_HEIGHT))
        if not is_video:
            # Directory images are not assumed to be a temporal sequence.
            detectors = create_detectors()
        overlays = []
        row = {'frame': name, 'time_s': '' if stamp is None else round(stamp, 4)}
        for key, detector in detectors.items():
            started = time.perf_counter()
            result = detector.process(frame, frame_time=stamp)
            elapsed = (time.perf_counter() - started) * 1000
            usable = lane_is_usable(result, cfg)
            measured = usable and not result.estimated and result.left_found and result.right_found
            estimated = usable and result.estimated
            counts[key]['frames'] += 1
            counts[key]['both_observed_usable'] += int(measured)
            counts[key]['estimated_usable'] += int(estimated)
            counts[key]['unusable'] += int(not usable)
            counts[key]['process_ms'].append(elapsed)
            for suffix, value in (('left', result.left_found), ('right', result.right_found),
                                  ('confidence', result.confidence), ('estimated', result.estimated),
                                  ('usable', usable), ('centre_px', result.lane_center_px),
                                  ('offset', result.offset), ('elapsed_ms', elapsed)):
                row[key + '_' + suffix] = value
            overlay = result.overlay.copy()
            cv2.putText(overlay, key.upper(), (8, 44), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 255, 255), 2)
            overlays.append(overlay)
        if markings:
            candidates, candidate_overlay = markings.process(frame)
            row['candidate_count'] = len(candidates)
            row['candidate_bottom_x'] = '|'.join(f'{x.bottom_x:.1f}' for x in candidates)
            cv2.putText(candidate_overlay, 'MARKING CANDIDATES', (8,44),
                        cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,255),2)
            overlays.append(candidate_overlay)
        if scanline:
            proposal = scanline.process(frame)
            scanline_count += int(proposal.valid)
            row['scanline_pair_proposed'] = proposal.valid
            row['scanline_row_px'] = proposal.row
            row['scanline_left_px'] = proposal.left_x
            row['scanline_right_px'] = proposal.right_x
            row['scanline_centre_px'] = proposal.centre_x
            overlays.append(proposal.overlay)
        rows.append(row)
        if args.overlay_every and index % args.overlay_every == 0:
            cv2.imwrite(str(out / f'comparison_{index:05d}.jpg'), np.hstack(overlays))
    if not rows:
        raise ValueError('No frames could be decoded')
    for data in counts.values():
        elapsed = data.pop('process_ms')
        data['mean_ms'] = round(float(np.mean(elapsed)), 2)
        data['p95_ms'] = round(float(np.percentile(elapsed, 95)), 2)
    result = {'source': str(Path(args.video or args.images).resolve()),
              'mode': 'sequential video' if is_video else 'independent stills',
              'roi': args.roi, 'marking_candidates': args.markings,
              'scanline_review': {'frames_with_pair_proposal': scanline_count} if args.scanline else None,
              'note': 'Usability is a software gate, not verified lane correctness or physical performance. '
                      'Processing time includes drawing and is not Pi performance.',
              'opencv': cv2.__version__, 'detectors': counts}
    (out / 'summary.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    with (out / 'frames.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(result, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
