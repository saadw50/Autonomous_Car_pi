# Wide-view hybrid lane detection

**25 December 2026 · Laptop CPU replay**

[Comparison gallery](labeled/README.md) · [Two-page PDF](results/Joity_CPU_Detector_Comparison.pdf) · [Latest Pi run](pi/README.md) · [Training guide](RETRAINING.md) · [Change log](../../dir.md)

A bend can be visible in the distance while the lane looks straight near the car. In this frame, the sliding-window branch picks up the right bend and the U-Net branch still says straight. The combined decision is right.

![Full-width right bend with different U-Net and sliding-window votes and their ground projections](labeled/reviewed/hand-0005.jpg)

## How the detector works

The IMX708 preview uses the full sensor width at **640 × 360**. Calibration maps the visible floor to an **800 × 368** bird’s-eye canvas. Each branch fits quadratic curves to the observed tape and checks for a change in heading farther ahead.

1. **U-Net** estimates tape at 288 × 160, resizes the probabilities, maps them back to camera coordinates and thresholds at 0.5.
2. **Sliding windows** starts from the classical white-tape mask. It searches eight horizontal bands, fits a quadratic on each side and keeps supported pixels.
3. **Look-ahead** needs a matching current direction and at least one agreement in the preceding two frames, without an opposite turn. The simpler paired-fit baselines require three consecutive votes.
4. **Combined decisions** takes the two confirmed direction labels. A bend takes precedence over straight or unclear. Conflicting bends return unclear. With no bend, one straight vote suffices. The combined result uses the U-Net tracker for lane-pair status. [Decision function](src/fusion.py) · [Two-branch replay](src/replay.py)

The direction describes the path ahead. A label can be correct even if the near tracker has lost a boundary. [This example](labeled/guided/hand-2478.jpg) shows a right bend with a U-Net tracker state of STOP. A bend label alone does not authorize steering.

## Seven methods on the same 199 reviewed views

| Method | Right / 146 | Straight / 53 | Unclear | Correct / 199 | Accuracy | Macro F1 |
|---|---:|---:|---:|---:|---:|---:|
| OpenCV + paired fit | 22 | 39 | 97 | 61 | 30.65% | 42.42% |
| U-Net + paired fit | 18 | 43 | 87 | 61 | 30.65% | 40.23% |
| Sliding windows + look-ahead | 134 | 51 | 3 | 185 | 92.96% | 92.20% |
| U-Net + look-ahead | 132 | 53 | 0 | 185 | 92.96% | 91.65% |
| U-Net mask → windows + look-ahead | 132 | 53 | 0 | 185 | 92.96% | 91.65% |
| U-Net windows + both masks for look-ahead | 134 | 52 | 2 | 186 | 93.47% | 92.68% |
| **Combined decisions** | **136** | **53** | **0** | **189** | **94.97%** | **93.92%** |

Using U-Net directly as the sliding-window mask produced no improvement over the original U-Net look-ahead method. Combining the two independent votes recovered four additional views versus each individual branch. All ten remaining errors were right bends labeled straight. On 187 of the 199 views the combined label was correct and the U-Net tracker had two confirmed, observed edges.

**How the samples were selected.** The [December 22 audit](../wide_view_20261222/README.md) screened 9,575 frames using the existing U-Net tracker before visual review. Removing one stationary inspection from the 200 retained images left 199 from 13 recordings, including 90 from drive runs, 104 from hand guidance and five from a remote-control session. The review set favors scenes the original tracker accepted. All straight labels come from older crops. There are **no physical left bends** in this comparison.

Each endpoint starts with fresh tracker state and up to 14 preceding frames from the same recording, in timestamp order. The older 640 × 480 crop is placed in the calibrated wide canvas. Its black margins contain no observations. Accuracy counts uncertain decisions as misses. Macro F1 averages the right and straight class F1 scores.

### Two checks on the result

| Check | U-Net + look-ahead | Windows + look-ahead | Combined |
|---|---:|---:|---:|
| 133 reviewed views without known recording overlap with segmentation training or validation | 126/133 | 128/133 | **130/133** |
| 67 regularly sampled views of one guided right bend | 38/67 | 48/67 | **50/67** |
| Same guided views, also requiring a confirmed pair | 33/67 | 38/67 | **44/67** |

The 133 views comprise 117 right and 16 straight examples. They remain a subset of the original review. The guided check samples every 84th frame starting at index 42 and keeps windows entirely within frames 0–1089 or 2041–6544. This omits hand interference, camera repositioning and laptop views. The combined method left 17 guided views unclear. Two endpoints appear in both the 67-view and 199-view sets. Keep the scores separate.

## Runtime and evidence

A separate single-worker test ran both branches sequentially on two complete clips (35 + 60 frames). It measured **14.39 frames/s**, **69.65 ms** median and **73.12 ms** at the 95th percentile on a Ryzen 9 8945HX laptop CPU. It excludes decoding, rendering, object detection and control. All 19 reviewed endpoints from those clips reproduced the saved votes in a separate window check. The Pi has no measured hybrid speed.

- [All scores](results/summary.csv) · [By recording](results/by_recording.csv) · [Six individual pipelines](results/predictions.csv) · [Combined predictions](results/fusion.csv)
- [Concurrent worker timings](results/timing.csv) · [CPU configuration and model hash](results/resources.json) · [Two-branch timings](results/combined_runtime.csv) · [Runtime summary](results/combined_runtime.json)
- [Earlier 449-frame benchmark](../lane_turn_detection/README.md) · [Wide-view audit and external transfer test](../wide_view_20261222/README.md)

## Verify or replay

From this directory, run `python src/fusion.py` with standard Python and assertions enabled. It rebuilds the combined votes from the six saved outputs, checks each gallery reference and verifies 21 summary rows. This check requires no camera, model, PyTorch or network.

To try the same hybrid on **your own constant-rate 640 × 360 recording**, use Python with NumPy and OpenCV and a compatible ONNX file. Use a new output name.

```bash
python -m pip install numpy opencv-python
python src/replay.py track.avi candidate.onnx predictions.csv
```

The example uses the file’s nominal frame rate and continuous state. The benchmark used recorded timestamps and short windows. For exact image inference you need the original recordings, timestamps and weights, which are not distributed here. Only the two-branch winner has a standalone video runner. The comparison labels and metrics are reproducible from the published CSVs. The code in this folder has no motor interface.
