# Labeled comparison gallery

[Method and results](../README.md) · [All image labels](index.csv) · [Pi display and last run](../pi/README.md)

Open a frame number to see the two camera overlays and their ground projections. The left panel uses U-Net and the right panel uses sliding windows. Orange and blue trace the left and right tape. Green marks the fitted centre when a curve is available. The tracker state reports near-edge support. The top row compares the visible route with the combined CPU prediction.

![Full-width example with differing branch labels](reviewed/hand-0005.jpg)

## Browse by recording

Frame numbers are zero-based within each recording. Full-width captures use 640 × 360. Older crops have black margins where floor pixels were never captured. No laptop-only frames, mirror images or stationary inspections are included.

| Set | Recording | Camera | Reference | Correct | Wrong | Unclear | Gallery pages |
|---|---|---|---|---:|---:|---:|---|
| reviewed | drive | full width | RIGHT | 7/8 | 1 | 0 | [1](reviewed/drive-1.md) |
| reviewed | hand | full width | RIGHT | 97/97 | 0 | 0 | [1](reviewed/hand-1.md) · [2](reviewed/hand-2.md) · [3](reviewed/hand-3.md) · [4](reviewed/hand-4.md) · [5](reviewed/hand-5.md) · [6](reviewed/hand-6.md) · [7](reviewed/hand-7.md) |
| reviewed | legacy_01 | older crop | RIGHT | 1/3 | 2 | 0 | [1](reviewed/legacy_01-1.md) |
| reviewed | legacy_02 | older crop | RIGHT | 10/12 | 2 | 0 | [1](reviewed/legacy_02-1.md) |
| reviewed | legacy_04 | older crop | RIGHT | 7/8 | 1 | 0 | [1](reviewed/legacy_04-1.md) |
| reviewed | legacy_05 | older crop | RIGHT | 10/11 | 1 | 0 | [1](reviewed/legacy_05-1.md) |
| reviewed | legacy_07 | older crop | STRAIGHT | 11/11 | 0 | 0 | [1](reviewed/legacy_07-1.md) |
| reviewed | legacy_08 | older crop | STRAIGHT | 14/14 | 0 | 0 | [1](reviewed/legacy_08-1.md) |
| reviewed | legacy_09 | older crop | STRAIGHT | 12/12 | 0 | 0 | [1](reviewed/legacy_09-1.md) |
| reviewed | legacy_10 | older crop | STRAIGHT | 9/9 | 0 | 0 | [1](reviewed/legacy_10-1.md) |
| reviewed | legacy_11 | older crop | STRAIGHT | 2/2 | 0 | 0 | [1](reviewed/legacy_11-1.md) |
| reviewed | legacy_12 | older crop | RIGHT | 4/7 | 3 | 0 | [1](reviewed/legacy_12-1.md) |
| reviewed | legacy_14 | older crop | STRAIGHT | 5/5 | 0 | 0 | [1](reviewed/legacy_14-1.md) |
| guided | hand | full width | RIGHT | 50/67 | 0 | 17 | [1](guided/hand-1.md) · [2](guided/hand-2.md) · [3](guided/hand-3.md) · [4](guided/hand-4.md) · [5](guided/hand-5.md) |

The 199 reviewed views and 67 guided views are separate comparisons. Two endpoints appear in both sets. Do not add them together.

## Every missed bend in the reviewed set

The ten missed right bends were classified as straight.

| Recording | Frame | Reference | U-Net | Windows | Hybrid |
|---|---:|---|---|---|---|
| drive | [5](reviewed/drive-0005.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |
| legacy_01 | [49](reviewed/legacy_01-0049.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |
| legacy_01 | [52](reviewed/legacy_01-0052.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |
| legacy_02 | [23](reviewed/legacy_02-0023.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |
| legacy_02 | [44](reviewed/legacy_02-0044.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |
| legacy_04 | [26](reviewed/legacy_04-0026.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |
| legacy_05 | [24](reviewed/legacy_05-0024.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |
| legacy_12 | [29](reviewed/legacy_12-0029.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |
| legacy_12 | [31](reviewed/legacy_12-0031.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |
| legacy_12 | [35](reviewed/legacy_12-0035.jpg) | RIGHT | STRAIGHT | STRAIGHT | **STRAIGHT** |

## Every uncertain guided view

The hybrid returned UNCLEAR on 17 of the 67 guided views.

| Recording | Frame | Reference | U-Net | Windows | Hybrid |
|---|---:|---|---|---|---|
| hand | [3234](guided/hand-3234.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [3318](guided/hand-3318.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [3402](guided/hand-3402.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [3486](guided/hand-3486.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [3570](guided/hand-3570.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [4242](guided/hand-4242.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [4326](guided/hand-4326.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [4410](guided/hand-4410.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [4494](guided/hand-4494.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [4578](guided/hand-4578.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [5166](guided/hand-5166.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [5250](guided/hand-5250.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [5334](guided/hand-5334.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [5418](guided/hand-5418.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [5838](guided/hand-5838.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [6090](guided/hand-6090.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |
| hand | [6258](guided/hand-6258.jpg) | RIGHT | UNCLEAR | UNCLEAR | **UNCLEAR** |

## When the branches differed on the reviewed set

| Recording | Frame | Reference | U-Net | Windows | Hybrid |
|---|---:|---|---|---|---|
| hand | [5](reviewed/hand-0005.jpg) | RIGHT | STRAIGHT | RIGHT | **RIGHT** |
| hand | [5868](reviewed/hand-5868.jpg) | RIGHT | STRAIGHT | RIGHT | **RIGHT** |
| hand | [6023](reviewed/hand-6023.jpg) | RIGHT | STRAIGHT | RIGHT | **RIGHT** |
| hand | [6166](reviewed/hand-6166.jpg) | RIGHT | STRAIGHT | RIGHT | **RIGHT** |
| legacy_04 | [36](reviewed/legacy_04-0036.jpg) | RIGHT | RIGHT | STRAIGHT | **RIGHT** |
| legacy_04 | [46](reviewed/legacy_04-0046.jpg) | RIGHT | RIGHT | UNCLEAR | **RIGHT** |
| legacy_07 | [21](reviewed/legacy_07-0021.jpg) | STRAIGHT | STRAIGHT | UNCLEAR | **STRAIGHT** |
| legacy_14 | [91](reviewed/legacy_14-0091.jpg) | STRAIGHT | STRAIGHT | UNCLEAR | **STRAIGHT** |
