# White-tape lane and bend detection

This benchmark tests whether the Raspberry Pi car's camera preview can identify a left or right bend on its indoor two-tape track. It replays **449 saved camera images** on a laptop. Every one of the **256 frames with a visibly identifiable bend** includes a labelled comparison between the full camera image and the preview output. The preview runs on camera input only.

![A real right bend, a mirrored left bend, and a visible right bend the preview left unclear](results/examples.jpg)

## Results from 10 December 2026

| Visible in the full camera image | Frames | `LEFT BEND` | `RIGHT BEND` | `STRAIGHT` | `UNCLEAR` |
| --- | ---: | ---: | ---: | ---: | ---: |
| Right bend, real footage | 189 | 0 | **10** | 42 | 137 |
| Left bend, horizontally mirrored footage | 67 | **4** | 0 | 28 | 35 |
| Lane visible with no bend | 92 | 0 | 0 | 70 | 22 |
| No lane visible | 90 | 0 | 0 | 0 | 90 |
| Ambiguous view | 11 | 0 | 0 | 0 | 11 |

The strongest real right-bend sequence held `RIGHT BEND` across frames **50–55**, spanning **1.02 seconds**. The preview confirmed the correct direction in **14 of 256** visible-bend frames. The main failure cases were bends beyond the fitted area and close views where one tape fell below the look-ahead row. The left result comes from a horizontal mirror of the real right reference. The physical left bend remains unverified. [Full test report](docs/REPORT.md)

## Directory guide

| Path | Contents |
| --- | --- |
| [Labelled gallery](results/README.md) | 256 images sorted by capture and frame, plus examples of correct labels and missed bends |
| [Results](results/) | Exact confirmed intervals, every frame's output, visible-bend rows, and the summary |
| [Data and provenance](data/README.md) | Input manifest, manual reference labels, timestamps, mirror calibration, and the camera archive checksum |
| [Report](docs/REPORT.md) | Test scope, results by direction, and failure examples |
| [Source](src/) | Reproducible snapshot of the camera preview, tape detection, perspective transform, and unit tests |
| [Replay runner](replay.py) | Recreates the labelled gallery, frame tables, and summary using the supplied preview source |

## Reproduce the test

Install Python 3.14 on the laptop and run these commands from `benchmarks/lane_turn_detection` in the repository. Extract the archive here so that `lane_turn_dataset_20261210/manifest.csv` exists. [Download the 449 camera inputs](https://github.com/saadw50/Autonomous_Car_pi/releases/download/lane-turn-benchmark-20261210/lane_turn_test_dataset_20261210.zip)

```text
python -m pip install -r requirements.txt
python replay.py --dataset lane_turn_dataset_20261210 --out retest
```

The report uses Python 3.14.3, OpenCV 5.0.0.93 and NumPy 2.5.2 on Windows. The runner writes to a new output directory. Compare its `summary.json` with the published summary. [Published summary](results/summary.json)

To rerun the strongest physical clip with the normal preview command and exercise the direction unit tests, run the following from the benchmark directory after extracting the archive.

```text
cd src
python -m unittest discover -s tests -v
python -m tools.preview_track_turns --images ../lane_turn_dataset_20261210/images/right_hand_guided --timestamps ../data/right_hand_guided_times.csv --out ../preview_right
```

The unit tests use generated tape traces. The replay uses recorded timestamps for sequences and treats historical no-lane stills independently. The resulting scores measure camera outputs on this test set. [All frame results](results/all_frame_results.csv)
