# Left and right bend detection on saved track footage

10 December 2026 · Offline replay on the laptop

I reviewed all **449 frames** in the test kit and labelled **256** where a person could see which way the intended tape lane turned in the full camera image. The current preview confirmed the correct direction on **10/189 real right-bend frames** and **4/67 mirrored left-bend frames**. The real right bend was confirmed in two camera recordings. The kit contains no independently recorded physical left bend.

![Visible direction and preview labels on four examples](../results/examples.jpg)

## Results by visible direction

| Full-image reference label | Frames | Preview `LEFT` | Preview `RIGHT` | Preview `STRAIGHT` | Preview `UNCLEAR` |
| --- | ---: | ---: | ---: | ---: | ---: |
| Real right bend | 189 | 0 | 10 | 42 | 137 |
| Mirrored left bend | 67 | 4 | 0 | 28 | 35 |
| Lane visible, no bend | 92 | 0 | 0 | 70 | 22 |
| No lane visible | 90 | 0 | 0 | 0 | 90 |
| Ambiguous view | 11 | 0 | 0 | 0 | 11 |
| **All frames** | **449** | **4** | **10** | **140** | **295** |

There were zero opposite-direction labels on visible bends and zero turn labels on the 182 no-bend and no-lane frames. On 242 of 256 visible-bend frames the preview did not confirm a bend. The frames are successive views of a small number of recordings, including the same physical bend, so these counts describe replay coverage on this kit. The mirror uses the same underlying footage as the right reference.

## Confirmed bend intervals

| Capture | Preview label | Frame numbers | Time from recording start |
| --- | --- | --- | --- |
| Real right reference | `RIGHT BEND` | 53–56 | 3.125–3.298 s |
| Real hand-guided right approach | `RIGHT BEND` | 50–55 | 9.986–11.006 s |
| Horizontally mirrored right reference | `LEFT BEND` | 53–56 | 3.125–3.298 s |

The hand-guided clip gives the longest confirmed real bend in the kit, about **1.02 seconds between the first and last `RIGHT BEND` labels**. [Real right example](../results/labelled_frames/right_hand_guided/frame_0052.jpg) · [Mirrored left example](../results/labelled_frames/left_mirrored/frame_0054.jpg)

## Where the preview misses bends

* **Far bend.** All 25 frames in the group named `straight_reference` show the near lane heading straight with a visible right bend farther ahead. The preview gave `STRAIGHT` on five and `UNCLEAR` on twenty. The full-image label counts the distant bend even when the preview's fitted section does not yet cover it.
* **Close bend.** In hand-guided frame 76 the intended tapes visibly bend right, but the inner tape starts below the configured look-ahead row. The preview cannot form a measured pair there and displays `UNCLEAR`. [Labelled close view](../results/labelled_frames/right_hand_guided/frame_0076.jpg)

## Review and replay

I reviewed the original frames before comparing them with the preview outputs. A direction label required a clear left or right bend in the intended tape lane somewhere in the full camera image. The manual ranges mark motion blur, hand occlusion, and a clipped tape next to a distracting marking as ambiguous. I also verified that all 67 mirrored images are exact horizontal flips. The replay used the saved timestamps and three-frame confirmation for sequences and treated the old floor stills independently. The preview code was used as-is. These results measure bend recognition on saved images. Driving through a turn and detecting the physical left bend still need their own evidence.

The per-frame CSV carries the full-image label, the confirmed preview label, the single-frame candidate, the tape-pair status and the corresponding image path. The separate native preview run using the original hand-guided capture timestamps reproduced all six `RIGHT BEND` labels on frames 50–55.

[Visible-bend results](../results/visible_bend_results.csv) · [All frame results](../results/all_frame_results.csv) · [Manual label ranges](../data/reference_ranges.csv) · [Confirmed intervals](../results/confirmed_bend_intervals.csv) · [Machine-readable summary](../results/summary.json)

[Replay instructions](../README.md#reproduce-the-test)
