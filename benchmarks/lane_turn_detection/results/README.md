# Labelled results gallery

Each overlay shows the manually identified bend direction from the full image and the label emitted by the preview. The folders use the original capture names and frame numbers. The second straight recording, distracting-marking clip, and historical floor stills appear in the 449-row result table. [All frames](all_frame_results.csv) · [Visible bends only](visible_bend_results.csv)

| Labelled capture | Images | Confirmed direction and frame range |
| --- | ---: | --- |
| [Real right reference](labelled_frames/right_reference/) | 67 | `RIGHT BEND` on 53–56 |
| [Real hand-guided right approach](labelled_frames/right_hand_guided/) | 97 | `RIGHT BEND` on 50–55 |
| [Real straight approach with a distant right bend](labelled_frames/straight_reference/) | 25 | `STRAIGHT` or `UNCLEAR` throughout |
| [Mirrored left reference](labelled_frames/left_mirrored/) | 67 | `LEFT BEND` on 53–56 |

Start with frame 52 of the hand-guided approach for a real right-bend detection and frame 54 of the mirrored right reference for a left-bend detection. Hand-guided frame 76 shows a clear right turn in the full image and an `UNCLEAR` preview. [Real right](labelled_frames/right_hand_guided/frame_0052.jpg) · [Mirrored left](labelled_frames/left_mirrored/frame_0054.jpg) · [Missed right](labelled_frames/right_hand_guided/frame_0076.jpg)

`visible_direction` is the full-image reference and `preview_label` is the confirmed detector output. `single_frame_candidate` is the curve label before temporal confirmation. `two_observed_tapes` flags measured boundaries and `estimated_tape` identifies a one-boundary estimate. `labelled_image` is relative to this folder. [Manual labels for every frame](visual_labels.csv) · [Confirmed intervals](confirmed_bend_intervals.csv) · [Replay totals](summary.json)
