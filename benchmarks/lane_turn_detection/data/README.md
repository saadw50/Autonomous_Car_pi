# Camera files and reference labels

The archive holds **382 recorded frames** from the project and **67 mirrored right-reference frames**. The two corresponding groups share camera content. All replay inputs are 640 × 480 pixels. The archive also preserves the earlier subset check. The full-image labels and scores in this repository cover every frame. [Camera input archive](https://github.com/saadw50/Autonomous_Car_pi/releases/download/lane-turn-benchmark-20261210/lane_turn_test_dataset_20261210.zip) · [Full-image results](../results/all_frame_results.csv)

| Archive | Size in bytes | SHA-256 |
| --- | ---: | --- |
| `lane_turn_test_dataset_20261210.zip` | 84,916,354 | `fd4a278298756598fed209694bf4909b6bb7277d9cbc9eec96c8f6cb4393d6fe` |

## Group order and provenance

| Capture group | Frames | Source |
| --- | ---: | --- |
| `straight_reference` | 25 | Recorded approach with a right bend visible farther ahead |
| `straight_second_recording` | 40 | Separate straight section |
| `right_reference` | 67 | Recorded right approach used during preview development |
| `right_hand_guided` | 100 | Separate hand-guided right approach with blur and occlusion in some frames |
| `left_mirrored` | 67 | Exact horizontal flips of `right_reference` with mirrored calibration |
| `ambiguous_marking` | 60 | Recorded straight section with a distracting adjacent marking and later clipping |
| `no_lane` | 90 | Historical floor stills with no intended tape lane |

`group` and `source_index` identify a frame across the CSVs. `image` is the path inside the extracted archive. `source` is a path from the original collection and identifies provenance. `time_s` is relative to the recording start and is empty for independent stills. The manifest's `expected_turn_in_reviewed_window` field is the older subset annotation. [Input manifest](manifest.csv) · [Group metadata](groups.json)

For the full-image review, `reference_ranges.csv` assigns a human label over each inclusive range. `tape_labels.csv` contains the smaller tape-position check at selected camera rows. The `*_times.csv` files can be used with the preview CLI. [Full-image reference ranges](reference_ranges.csv) · [Tape position samples](tape_labels.csv) · [Mirrored calibration](mirror_calibration.json)
