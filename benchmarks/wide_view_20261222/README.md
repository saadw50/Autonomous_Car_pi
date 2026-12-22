# Wide-view lane detection on a white-tape track

**22 December 2026** · Raspberry Pi 5 · IMX708 camera · Arduino Uno

[Printable report](lane-results.pdf) · [External videos and results](external_clips.csv) · [Track recordings](recordings.csv) · [Review decisions](review.csv) · [Recorded approach](approach.csv) · [Earlier model comparison](earlier_methods.csv)

**The detector recognized a right bend on the project track. It accepted no lane pair in 1,439 frames from three external recordings.** This version depends on the appearance and geometry of the original course. The priority for the next dataset is real left bends and long straights at the current camera setting.

## How the detector works

The camera provides a full-width 640 × 360 image. A calibrated projection maps the floor into an 800 × 368 bird’s-eye view. A compact U-Net predicts tape at 288 × 160. The tracker fits the two boundaries and estimates the lane centre. A separate check looks farther ahead for a bend. YOLOv8n handles objects separately.

An accepted pair requires two observed boundaries, a tracker state of `PAIR`, a usable lane and no estimated side. The tracker first needs five paired observations. The direction check can still return `UNCLEAR` with a good pair. A missing tape can fall outside the camera view while the car remains on the track. Measuring wheel clearance requires another view or a physical measurement.

## External replay

| Source | Scene | Frames | Accepted pairs | Tracker STOP |
|---|---|---:|---:|---:|
| [DeepPiCar](https://github.com/dctian/DeepPiCar/blob/d01bd627c0bbbf4d167cbfdd9ad86f4741c3496c/models/lane_navigation/data/images/video01.avi) | Two blue tape boundaries on wood | 222 | 0 | 222 |
| [Safat99](https://github.com/Safat99/openCV-based-Autonomous-car-with-Raspberry-Pi/blob/9bf78c39af750740c077f125555b309f771054c6/assets/videos/vid1.mp4) | One broad white strip on tile | 733 | 0 | 733 |
| [Udacity](https://github.com/udacity/CarND-Advanced-Lane-Lines/blob/91b080357290da37f533e2d0832f601c3e770d51/challenge_video.mp4) | Road video with painted lane markings | 484 | 0 | 484 |
| **Total** | **Primary replay** | **1,439** | **0** | **1,439** |

All primary frames returned `UNCLEAR`. STOP here describes the tracker’s software output. This replay ran on a laptop with no motor connection. The external recordings had no verified per-frame reference boundaries for this test. The table measures how often this particular setup accepted a pair. It cannot establish lane accuracy or the performance of the original cars.

The scene check rejected 217 of 222 DeepPiCar frames. The other five lacked tape support at the steering row. All 733 Safat99 frames failed the scene check. A track with a single stripe supplies a different steering cue from a paired lane.

On the Udacity clip, the scene check rejected 412 of 484 frames. Another 71 lacked tape support at the steering row, and one yielded no confirmed pair. Across all three clips, the scene check rejected 1,362 of 1,439 frames (94.6%). These results describe the whole pipeline. They cannot isolate the contribution of the U-Net.

### Test conditions

- The external inputs come from the original clips linked above. [Clip details](external_clips.csv) include pinned source revisions, SHA-256 checksums, dimensions and frame rates. No project camera frames, synthetic scenes or mirrors enter this test.
- OpenCV 5.0.0 decoded each clip in order. Each pass began with a fresh `unet-wide` tracker and smoothing enabled. Time was the zero-based frame number divided by the clip’s reported frame rate. Camera calibration and weights stayed fixed.
- The primary replay kept the complete view. The two 4:3 videos became 480 × 360 with 80 black pixels on each side. A second pass resized them to 640 × 480 and cut 60 pixels from the top and bottom. That pass also yielded zero accepted pairs in 955 frames. It reuses the same recordings, so the total counts each frame once. The 16:9 road clip used the full 640 × 360 frame.
- [Frame intervals](external_intervals.csv) combine identical consecutive outputs. Frame numbers start at one and include both ends. The `fit` rows form the primary replay. The `crop` rows show the second pass.
- Model file SHA-256 is `345839872b1396ac371365fec911cd1dfb8208c066bba7b422fd9f19122a4547`. This release contains measurements and review records. It does not distribute the trained weights, source videos or private recordings.

## How much of the project dataset is usable?

| Recording group | Frames | Left candidates | Right candidates | Straight candidates | Total candidates |
|---|---:|---:|---:|---:|---:|
| Hand-pushed, 22 Dec | 8,401 | 0 | 3,173 | 957 | 4,130 |
| Powered approach, 22 Dec | 35 | 0 | 21 | 4 | 25 |
| 15 earlier recordings, 3 and 6 Dec | 1,139 | 0 | 296 | 484 | 780 |
| **Total** | **9,575** | **0** | **3,490** | **1,445** | **4,935** |

The audit used 17 separate sequences. Each started with a fresh tracker and its recorded timing. Older 640 × 480 crops were mapped into their calibrated positions in the wide image. Empty margins cannot restore unseen parts of the floor. Stationary setup repeats, overlays, copied subsets, synthetic scenes, mirrors and negative examples were excluded.

Of 9,575 distinct frame hashes, 4,188 lacked a usable pair and 446 had a pair with unclear direction. Review rejected six apparent left bends on straight sections. The remaining 4,935 are candidates for checking. Adjacent frames can show almost the same view.

### Visual review

| Recording group | Reviewed left | Reviewed right | Reviewed straight | Kept |
|---|---:|---:|---:|---:|
| Hand-pushed | 0 | 97 | 0 | 97 |
| Powered approach | 0 | 8 | 0 | 8 |
| Earlier recordings | 0 | 42 | 53 | 95 |
| **Total** | **0** | **147** | **53** | **200** |

Sampling separated views by at least 0.25 seconds within each source and filtered similar road crops. Of 299 sampled views, 99 were held out for issues including clipping, obstruction or poor visibility. Review changed 14 predicted straights to right bends visible farther ahead. The 200 retained labels are a subset of the 4,935 candidates. They describe route direction only. U-Net training also needs pixel-level tape masks.

All 53 retained straight examples came from the older camera crop. All 105 retained full-width examples show right bends. A model could learn the camera format instead of the bend. Collect each direction with the same camera setup, include partial tape visibility and reserve entire runs for testing.

[Recording totals](recordings.csv) use `hand`, `drive` and anonymized `legacy` IDs. [Review decisions](review.csv) use a one-based index within each audited recording. `HOLD` marks excluded samples. Direction labels describe the visible route ahead.

## What the hardware demonstrated

**Earlier powered approach.** The controller logged 35 processed frames and 2.574 seconds of armed operation. It saw both edges in every frame. Live labels comprised 17 right, 13 straight and five unclear. A visual object alert ended the run and the Arduino acknowledged disarm. The saved image suggests a false alarm. The car approached the bend. The recording ends before a completed turn.

**Replay of that same approach.** The first four frames went to acquisition. Six more had a pair but unclear direction. Filtering the remaining frames yielded 21 right and four straight. The [side-by-side timeline](approach.csv) preserves the live and replay columns. A live observation of two edges can precede tracker confirmation.

**Stationary check.** A separate camera test saw both tapes in 172 frames, with 171 right labels and one unclear. The motor interface was simulated. These frames are excluded from the 9,575-frame audit.

**Operating limits.** A later configuration displayed ordinary YOLO detections without braking for them. Ultrasonic ranging was disabled in the recorded firmware. STOP-sign handling remained separate. No powered run here validates the later configuration or collision avoidance.

## Earlier comparison on the narrower camera view

On 18 December, five methods were checked against 83 visible tape crossings at two image rows in 24 selected frames from two recorded approaches. A match required a prediction within 15 pixels. Extra predictions had no matching reference. The last two columns count tracker states across all 108 frames of the same two runs.

| Method | Matched / 83 | Extra | Confirmed pair | One-side estimate |
|---|---:|---:|---:|---:|
| OpenCV | 83 | 20 | 89 | 10 |
| U-Net on camera view | 79 | 0 | 85 | 9 |
| U-Net on bird’s-eye view | 83 | 1 | 90 | 9 |
| Fine-tuned YOLO11n segmentation | 83 | 1 | 89 | 10 |
| UFLDv2 with road weights | 0 | 6 | 0 | 0 |

[Complete tracker counts](earlier_methods.csv) include startup and stop states. Bird’s-eye U-Net and YOLO11n segmentation tied on marked crossings, with one additional confirmed pair for U-Net. This older comparison motivated the wide-view trial. The 83 crossings do not measure performance on a new course.

A separate PilotNet-style model predicted steering. Mean absolute error against 78 recorded commands was 0.0429 for camera input, 0.0508 for bird’s-eye input and 0.1215 for constant zero steering. This measures imitation of the earlier controller. The steering model supplies no boundary observations.

## Frequently asked questions

### Has the car completed both turns?

This evidence shows a physical approach to a right bend. It contains no confirmed full left or right turn with this setup. A mirrored right bend only tests software symmetry.

### Why can a bend label differ from the steering direction?

The bend label describes the route ahead. Steering also depends on the current lane centre. A small centring correction near the camera can point opposite the distant bend.

### Can a gyroscope recover a missing lane?

A gyroscope measures rotation. It cannot locate the tape. The tracker can briefly estimate one missing edge from a recent pair for up to 0.5 seconds. The dataset counts above exclude estimates.

### What would make the next test informative?

Use the same wide camera for real left bends, straights and right bends. Label both edges and their visibility. Evaluate on separate recordings with measured wheel clearance. Report false stops and completed turns separately.

[Earlier 449-frame preview benchmark](https://github.com/saadw50/Autonomous_Car_pi/blob/main/benchmarks/lane_turn_detection/README.md)
