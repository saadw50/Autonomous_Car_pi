"""Compare whole-image bend labels with the camera preview on the saved dataset."""

from __future__ import annotations

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import sys

import cv2
import numpy as np


HERE = Path(__file__).resolve().parent
DIRECTIONS = {'LEFT', 'RIGHT'}
REFERENCE_LABELS = {'LEFT': 'LEFT BEND', 'RIGHT': 'RIGHT BEND', 'NO_BEND': 'NO VISIBLE BEND',
                    'NO_LANE': 'NO LANE', 'AMBIGUOUS': 'AMBIGUOUS VIEW'}


def read_csv(path):
    with path.open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def reference_map():
    references = {}
    for row in read_csv(HERE / 'data' / 'reference_ranges.csv'):
        for index in range(int(row['first_frame']), int(row['last_frame']) + 1):
            key = row['group'], index
            if key in references:
                raise ValueError(f'Overlapping reference labels at {key}')
            references[key] = row
    return references


def same_direction_runs(rows):
    """Group confirmed matches into consecutive intervals within a recording."""
    runs = []
    for row in rows:
        if row['outcome'] != 'matched_direction':
            continue
        key = row['group'], row['visible_direction']
        index = row['source_index']
        if runs and key == (runs[-1]['group'], runs[-1]['direction']) and index == runs[-1]['last_frame'] + 1:
            runs[-1]['last_frame'] = index
            runs[-1]['last_time_s'] = row['time_s']
            runs[-1]['frames'] += 1
        else:
            runs.append({'group': row['group'], 'source_kind': row['source_kind'], 'direction': row['visible_direction'],
                         'first_frame': index, 'last_frame': index, 'first_time_s': row['time_s'],
                         'last_time_s': row['time_s'], 'frames': 1})
    return runs


def result_caption(panel, row):
    gap = 94
    canvas = np.full((panel.shape[0] + gap, panel.shape[1], 3), (30, 26, 22), np.uint8)
    canvas[gap:] = panel
    reviewed = REFERENCE_LABELS[row['visible_direction']]
    guess = row['preview_label']
    predicted = f'{guess} BEND' if guess in DIRECTIONS else guess
    source = 'MIRRORED REPLAY' if row['source_kind'] == 'mirrored' else 'REAL CAMERA'
    hit = row['outcome'] == 'matched_direction'
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(canvas, f'{source}    |    FRAME {row["source_index"]:04}', (14, 26), font, .58,
                (173, 191, 204), 1, cv2.LINE_AA)
    cv2.putText(canvas, f'Visible in full image    {reviewed}', (14, 67), font, .82,
                (244, 247, 250), 2, cv2.LINE_AA)
    cv2.putText(canvas, f'Preview    {predicted}', (655, 67), font, .82,
                (146, 244, 155) if hit else (67, 217, 251), 2, cv2.LINE_AA)
    return canvas


def replay(dataset, project, out):
    sys.path.insert(0, str(project.resolve()))
    from perception.turn_preview import TurnPreview
    from tools.preview_track_turns import draw_preview

    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    out.mkdir(parents=True, exist_ok=False)
    manifest = read_csv(dataset / 'manifest.csv')
    groups = json.loads((dataset / 'groups.json').read_text(encoding='utf-8'))
    lookup = {(row['group'], int(row['source_index'])): row for row in manifest}
    refs = reference_map()
    if set(refs) != set(lookup) or len(lookup) != len(manifest):
        raise ValueError('The reference labels must cover each input image exactly once')
    output_rows, reference_rows, samples = [], [], {}
    for group in groups:
        name = group['group']
        calibration = (json.loads((dataset / group['calibration']).read_text(encoding='utf-8'))
                       if group['calibration'] else None)
        independent = group['timing'] == 'independent stills'
        detector = TurnPreview(calibration, confirmation_frames=1 if independent else 3)
        inputs = [row for row in manifest if row['group'] == name]
        if len(inputs) != group['frames']:
            raise ValueError(f'Unexpected frame count in {name}')
        for item in inputs:
            index = int(item['source_index'])
            ref = refs[(name, index)]
            direction = ref['visible_direction']
            stamp = float(item['time_s']) if item['time_s'] else 0.
            image = cv2.imread(str(dataset / item['image']))
            if image is None or image.shape[:2] != (480, 640):
                raise ValueError(f"Cannot open 640 x 480 input {item['image']}")
            if ref['source_kind'] == 'mirrored':
                original = lookup['right_reference', index]['image']
                raw = cv2.imread(str(dataset / original))
                if not np.array_equal(image, cv2.flip(raw, 1)):
                    raise ValueError(f'Mirrored frame {index} does not match its source')
            if independent:
                detector = TurnPreview(confirmation_frames=1)
            result = detector.process(image, stamp)
            detected = result.label
            if direction in DIRECTIONS:
                outcome = ('matched_direction' if direction == detected else
                           'opposite_direction' if detected in DIRECTIONS else 'no_confirmed_bend')
            elif direction == 'AMBIGUOUS':
                outcome = 'ambiguous_reference'
            else:
                outcome = 'false_turn_label' if detected in DIRECTIONS else 'no_turn_agreement'
            reference = {'group': name, 'source_index': index, 'time_s': item['time_s'], 'image': item['image'],
                         'source': item['source'], 'source_kind': ref['source_kind'], 'visible_direction': direction,
                         'review_note': ref['review_note']}
            row = {**reference, 'preview_label': detected,
                   'single_frame_candidate': result.curve.label if result.curve is not None else 'UNCLEAR',
                   'projected_heading_change_deg': round(result.curve.heading_change, 2) if result.curve else None,
                   'lane_state': result.lane.state, 'lane_reason': result.lane.reason,
                   'two_observed_tapes': result.lane.left is not None and result.lane.right is not None,
                   'estimated_tape': result.lane.guess_x is not None, 'outcome': outcome, 'labelled_image': ''}
            if direction in DIRECTIONS:
                filename = out / 'labelled_frames' / name / f'frame_{index:04}.jpg'
                filename.parent.mkdir(parents=True, exist_ok=True)
                panel = draw_preview(image, detector.geometry, result, source='Camera view')
                panel = result_caption(panel, row)
                if not cv2.imwrite(str(filename), panel, [cv2.IMWRITE_JPEG_QUALITY, 91]):
                    raise OSError(f'Cannot write {filename}')
                row['labelled_image'] = filename.relative_to(out).as_posix()
                key = (name, index)
                if key in {('right_reference', 54), ('right_hand_guided', 52),
                           ('left_mirrored', 54), ('right_hand_guided', 76)}:
                    samples[key] = cv2.resize(panel, (590, 342), interpolation=cv2.INTER_AREA)
            reference_rows.append(reference)
            output_rows.append(row)
        print(f'{name}: {len(inputs)} frames', flush=True)

    bends = [row for row in output_rows if row['visible_direction'] in DIRECTIONS]
    write_csv(out / 'visual_labels.csv', reference_rows)
    write_csv(out / 'all_frame_results.csv', output_rows)
    write_csv(out / 'visible_bend_results.csv', bends)
    runs = same_direction_runs(output_rows)
    if runs:
        write_csv(out / 'confirmed_bend_intervals.csv', runs)
    images = [samples[k] for k in (('right_reference', 54), ('left_mirrored', 54),
                                    ('right_hand_guided', 52), ('right_hand_guided', 76))]
    cv2.imwrite(str(out / 'examples.jpg'), np.vstack((np.hstack(images[:2]), np.hstack(images[2:]))))

    summary = {'frames': len(output_rows), 'full_image_labels': dict(Counter(r['visible_direction'] for r in output_rows)),
               'bend_frames': len(bends), 'bend_outcomes': dict(Counter(r['outcome'] for r in bends)),
               'breakdown': {}, 'confirmed_runs': runs}
    for group in groups:
        name = group['group']
        subset = [row for row in output_rows if row['group'] == name]
        visible = [row for row in subset if row['visible_direction'] in DIRECTIONS]
        summary['breakdown'][name] = {'frames': len(subset), 'visible_bends': len(visible),
                                      'observed_pair_in_bend_frames': sum(r['two_observed_tapes'] for r in visible),
                                      'preview_labels_on_bend_frames': dict(Counter(r['preview_label'] for r in visible)),
                                      'matched': sum(r['outcome'] == 'matched_direction' for r in visible),
                                      'matching_curve_candidates': sum(r['single_frame_candidate'] == r['visible_direction']
                                                                        for r in visible),
                                      'false_turn_labels_on_non_bends': sum(r['outcome'] == 'false_turn_label'
                                                                               for r in subset)}
    (out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--project', type=Path, default=HERE / 'src', help='preview source directory')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    replay(args.dataset, args.project, args.out)
