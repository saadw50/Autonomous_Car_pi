"""Replay timed image stacks with an approximate IPM and three one-edge timeout policies."""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import time
from types import SimpleNamespace

import cv2
import numpy as np

import config
from perception.ipm_lane_review import BirdEyeReview, LaneStateReview
from perception.lane import LaneDetector, lane_is_usable
from tools.compare_lane_detectors import load_images


WINDOWS = (.5, 1.5, 2.)
LEFT, RIGHT, INFERRED = (48, 158, 255), (255, 163, 70), (58, 234, 240)


def offline_config():
    cfg = SimpleNamespace(**{key: getattr(config, key) for key in dir(config) if key.isupper()})
    cfg.ROI_TOP_Y, cfg.ROI_TOP_LEFT, cfg.ROI_TOP_RIGHT = .35, 0., 1.
    cfg.TOPHAT_KERNEL, cfg.LANE_MAX_SATURATION = 51, 55
    return cfg


def read_times(path, frames):
    path = Path(path)
    if path.suffix.lower() == ".json":
        shots = json.loads(path.read_text(encoding="utf-8"))["frames"]
        rows = [{"frame": shot["file"], "t": shot["capture_mono"]} for shot in shots]
        if rows:
            origin = float(rows[0]["t"])
            for row in rows:
                row["t"] = float(row["t"]) - origin
    else:
        with path.open(newline="", encoding="utf-8-sig") as file:
            rows = list(csv.DictReader(file))
        # Manual remote sessions save monotonic camera exposure times under
        # frame_mono. Preserve their actual spacing when replaying that session.
        if rows and "t" not in rows[0] and "frame_mono" in rows[0]:
            origin = float(rows[0]["frame_mono"])
            rows = [dict(row, t=float(row["frame_mono"]) - origin) for row in rows]
    if len(rows) != len(frames):
        raise ValueError("Timestamp count does not match image count")
    if rows and "frame" in rows[0]:
        if [row["frame"] for row in rows] != [name for name, _, _ in frames]:
            raise ValueError("The listed image names do not match the replay order")
    stamps = [float(row["t"]) for row in rows]
    if not np.isfinite(stamps).all() or any(a >= b for a, b in zip(stamps, stamps[1:])):
        raise ValueError("Replay timestamps must strictly increase")
    return stamps


def _polyline(img, points, colour):
    cv2.polylines(img, [np.rint(points).astype(np.int32)], False, colour, 2, cv2.LINE_AA)


def draw_overlay(frame, geometry, result, index, stamp, summaries, *, confirm_y=None, displayed_window=1.5):
    camera = frame.copy()
    top = geometry.warp(frame)
    top[~geometry.visible] = (20, 25, 26)
    y = geometry.anchor_y
    cv2.line(top, (0, y), (top.shape[1] - 1, y), (130, 141, 135), 1)
    cv2.line(camera, (0, geometry.roi_top), (camera.shape[1] - 1, geometry.roi_top), (105, 126, 101), 1)
    cv2.line(camera, (0, geometry.roi_bottom), (camera.shape[1] - 1, geometry.roi_bottom), (105, 126, 101), 1)
    if confirm_y is not None:
        cv2.line(camera, (0, confirm_y), (camera.shape[1] - 1, confirm_y), (200, 164, 64), 1)
        cv2.putText(camera, f"Near confirmation y={confirm_y}", (8, confirm_y + 18),
                    cv2.FONT_HERSHEY_SIMPLEX, .46, (225, 192, 87), 1, cv2.LINE_AA)
    observed = []
    for tape, colour in ((result.left, LEFT), (result.right, RIGHT)):
        if tape is None:
            continue
        points = np.array([(x, yy) for yy, x in sorted(tape.points.items())])
        _polyline(top, points, colour)
        _polyline(camera, geometry.to_image(points), colour)
        observed.append(tape.x)
        cv2.circle(top, (round(tape.x), y), 5, colour, -1, cv2.LINE_AA)
    if result.guess_x is not None:
        x = round(result.guess_x)
        for offset in (-27, -15, -3, 9, 21):
            cv2.line(top, (x, y + offset), (x, y + offset + 7), INFERRED, 2, cv2.LINE_AA)
        cv2.circle(top, (x, y), 6, INFERRED, 1, cv2.LINE_AA)
        observed.append(result.guess_x)
    if len(observed) == 2:
        cv2.circle(top, (round(sum(observed) / 2), y), 4, (240, 246, 240), -1, cv2.LINE_AA)

    right_panel = cv2.resize(top, (640, 400))
    pair = np.full((576, 1280, 3), (28, 25, 22), dtype=np.uint8)
    pair[45:525, :640] = camera
    pair[45:445, 640:] = right_panel
    age = "" if result.pair_age_s is None else f" | last pair {result.pair_age_s:.3f}s ago"
    for phrase, at, size, colour in [
        (f"CAMERA  |  frame {index:02}  /  t={stamp:.3f}s", (13, 29), .68, (241, 245, 239)),
        (f"APPROXIMATE BIRD'S-EYE VIEW  |  {displayed_window:.1f} s replay",
         (653, 29), .66, (241, 245, 239)),
        (result.state + age, (655, 473), .63, (241, 245, 239)),
        (result.reason, (655, 499), .53, (215, 224, 216)),
        ("Orange = observed left  |  Blue = observed right", (14, 553), .53, (223, 231, 225)),
        ("Yellow dash = missing-edge estimate  |  White = midpoint", (655, 523), .51, INFERRED),
        ("    ".join(summaries), (655, 553), .46, (221, 230, 224)),
    ]:
        cv2.putText(pair, phrase, at, cv2.FONT_HERSHEY_SIMPLEX, size, colour, 1, cv2.LINE_AA)
    return pair


def _row(result, geometry, prefix):
    left_x = result.left.x if result.left is not None else None
    right_x = result.right.x if result.right is not None else None
    observed_x = [left_x, right_x]
    image_x = {
        side: round(float(geometry.to_image([(x, geometry.anchor_y)])[0, 0]), 2)
        for side, x in zip(("left", "right"), observed_x) if x is not None
    }
    return {
        prefix + "_state": result.state,
        prefix + "_reason": result.reason,
        prefix + "_observed_left_image_x": image_x.get("left"),
        prefix + "_observed_right_image_x": image_x.get("right"),
        prefix + "_inferred_bev_x": result.guess_x,
        prefix + "_pair_age_s": result.pair_age_s,
        prefix + "_duplicate_count": result.duplicate_count,
        prefix + "_match_error_bev_px": result.match_error_px,
    }


def _prefix(window):
    return f"ipm_{window:.1f}".replace(".", "_")


def review(args):
    frames = list(load_images(args.images))
    stamps = read_times(args.timestamps, frames)
    calibration = json.loads(Path(args.calibration).read_text(encoding="utf-8"))
    cfg = offline_config()
    if calibration["image_size_px"] != [cfg.CAM_WIDTH, cfg.CAM_HEIGHT]:
        raise ValueError("Calibration image size does not match the recorder image size")
    geometry = BirdEyeReview(cfg, calibration["source_tl_tr_br_bl"],
                             look_y=args.look_y, span=calibration["destination_span_px"],
                             width=calibration["destination_width_px"])
    confirm_bev_row = None
    if args.confirm_y is not None:
        if not args.look_y < args.confirm_y < geometry.roi_bottom - 12:
            raise ValueError("The near confirmation row must be below the comparison row and inside the crop")
        confirm_bev_row = geometry.project_camera_row(args.confirm_y)
    trackers = {window: LaneStateReview(window, geometry.width, geometry.centre) for window in WINDOWS}
    hough = LaneDetector(cfg)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    timings = []
    data = []
    for index, ((name, image, _), stamp) in enumerate(zip(frames, stamps, strict=True)):
        start = time.perf_counter()
        obs = geometry.inspect(image)
        results = {window: tracker.update(obs, stamp, confirm_y=confirm_bev_row)
                   for window, tracker in trackers.items()}
        timings.append((time.perf_counter() - start) * 1000)
        baseline = hough.process(image, frame_time=stamp)
        row = {
            "frame_index": index, "image": name, "recorder_time_s": stamp,
            "baseline_hough_usable": lane_is_usable(baseline, cfg),
            "baseline_hough_estimated": baseline.estimated, "baseline_hough_confidence": baseline.confidence,
            "ipm_scene_ok": obs.scene_ok, "tapes_at_steering_row": len(obs.tapes),
            "far_only_traces": obs.far_only, "tape_coverage": obs.coverage, "dark_ratio": obs.dark_ratio,
        }
        for window, result in results.items():
            row.update(_row(result, geometry, _prefix(window)))
        data.append(row)
        if args.overlay_every and (index % args.overlay_every == 0 or index == len(frames) - 1):
            summaries = [f"{window:.1f}s {result.state}" for window, result in results.items()]
            displayed_window = .5 if args.confirm_y is not None else 1.5
            overlay = draw_overlay(image, geometry, results[displayed_window], index, stamp, summaries,
                                   confirm_y=args.confirm_y, displayed_window=displayed_window)
            if not cv2.imwrite(str(out / f"frame_{index:04d}.jpg"), overlay):
                raise RuntimeError("Could not write diagnostic image")
    with (out / "frames.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)

    policies = {}
    for window in WINDOWS:
        prefix = _prefix(window)
        states = Counter(row[prefix + "_state"] for row in data)
        reasons = Counter(row[prefix + "_reason"] for row in data if row[prefix + "_state"] == "STOP")
        locks = [row for row in data if row[prefix + "_state"] == "PAIR"]
        last_pair = locks[-1] if locks else None
        first_stop = next((row for row in data if locks and row["frame_index"] > locks[0]["frame_index"]
                           and row[prefix + "_state"] == "STOP"), None)
        policies[str(window)] = {
            "states": states, "stop_reasons": reasons,
            "last_locked_pair_frame": last_pair["frame_index"] if last_pair else None,
            "first_stop_after_lock": first_stop["frame_index"] if first_stop else None,
            "final_state": data[-1][prefix + "_state"],
            "final_pair_age_s": data[-1][prefix + "_pair_age_s"],
        }
    report = {
        "source": str(Path(args.images).resolve()), "frames": len(frames),
        "recorder_duration_s": stamps[-1] - stamps[0], "opencv": cv2.__version__,
        "warp": calibration, "warp_matrix": geometry.matrix.tolist(),
        "camera_comparison_row": args.look_y, "bird_eye_comparison_row": geometry.anchor_y,
        "camera_near_confirmation_row": args.confirm_y,
        "baseline_hough_usable": sum(row["baseline_hough_usable"] for row in data),
        "baseline_hough_estimated_usable": sum(
            row["baseline_hough_usable"] and row["baseline_hough_estimated"] for row in data
        ),
        "policies": policies,
        "laptop_ipm_median_ms": float(np.median(timings)),
        "laptop_ipm_p95_ms": float(np.percentile(timings, 95)),
        "scope": "Offline sequential replay only. Approximate warp, no labelled steering targets, no motor commands.",
    }
    (out / "summary.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--images", required=True, help="one chronological stack from a fixed camera")
    parser.add_argument("--timestamps", required=True, help="matching recorder CSV or camera-only capture.json")
    parser.add_argument("--calibration", required=True, help="four-point image-to-plane JSON")
    parser.add_argument("--out", required=True, help="new output directory")
    parser.add_argument("--look-y", type=int, default=320, help="camera comparison row, 320 by default")
    parser.add_argument("--confirm-y", type=int, help="camera row a selected tape must also cross")
    parser.add_argument("--overlay-every", type=int, default=1, help="0 disables images")
    args = parser.parse_args(argv)
    if args.overlay_every < 0:
        parser.error("--overlay-every must be nonnegative")
    review(args)


if __name__ == "__main__":
    main()
