# Autonomous Car test and change log

[Project overview](README.md) · [Hybrid results](benchmarks/hybrid_20261225/README.md) · [Labeled images](benchmarks/hybrid_20261225/labeled/README.md)

Add an entry for each new test or main algorithm change, newest first. Record the date, files or model version, what changed, hardware or replay mode, dataset, result, limitations and links. Keep previous measurements in their original folders. Mark incomplete tests and failed checks explicitly. A laptop result stays separate from any later Pi deployment.

## 25 December 2026

| Change or test | Evidence and outcome |
|---|---|
| Publication checks | [Score checker](benchmarks/hybrid_20261225/src/fusion.py) rebuilt 266 votes and checked 21 comparison rows. All 266 overlays were regenerated from their recorded windows and matched both branches and the saved combined decisions. |
| CPU training helper | [Training guide](benchmarks/hybrid_20261225/RETRAINING.md) and [script](benchmarks/hybrid_20261225/src/train.py). One-epoch synthetic smoke test with three training pairs and one validation pair. Maximum PyTorch/OpenCV logit difference 0.00000382. Existing research weights unchanged. |
| Offline video runner | [Hybrid runner](benchmarks/hybrid_20261225/src/replay.py) read the complete 35-frame archived video using file FPS. This is a functional check. The scored replay uses recorded timestamps. |
| Combined runtime | [Timing record](benchmarks/hybrid_20261225/results/combined_runtime.json). Two laptop clips, 95 frames, 69.65 ms median and 14.39 FPS. All 19 checked window decisions matched. No Pi inference timing for the hybrid. |
| Independent branch decisions | [Fusion rule](benchmarks/hybrid_20261225/src/fusion.py) uses the U-Net tracker for the near pair and combines the two look-ahead labels. 189/199 correct, 130/133 without known source overlap and 50/67 on the guided check. No physical left test. |
| Mask combinations | [Comparison](benchmarks/hybrid_20261225/results/summary.csv). U-Net into sliding windows gave 185/199. Adding the classical tape mask to the far check gave 186/199. |
| Original methods repeated | [Per-frame results](benchmarks/hybrid_20261225/results/predictions.csv). All 268 historical predictions and tracker states reproduced across four methods on 67 guided views. |
| Direction dataset review | [Gallery index](benchmarks/hybrid_20261225/labeled/index.csv). Removed one stationary inspection from 200 reviewed views. Kept 146 right bends and 53 straights across 13 runs. Excluded laptop views and hand interference from guided checks. |

## 22 December 2026

| Change or test | Evidence and outcome |
|---|---|
| Object display after the run | [Pi changes](benchmarks/hybrid_20261225/pi/README.md). Ordinary detections became display-only. STOP sign handling remained separate. Disarmed check returned 63 unclear frames. Ultrasonic range protection was off. |
| Powered approach | [35 original overlays](benchmarks/hybrid_20261225/pi/frames/README.md). Wide U-Net, smooth steering and YOLOv8n. Armed for 2.574 s. A likely false alarm ended the run. |
| Full-width camera | [Stationary preview](benchmarks/hybrid_20261225/pi/stationary.jpg). 640 × 360, 800 × 368 projection, 288 × 160 network input. 171 right and one unclear with simulated motor interface. |
| Dataset and transfer | [Archived report](benchmarks/wide_view_20261222/README.md). 9,575 local frames and 200 retained labels. Zero accepted pairs across 1,439 external frames. |

## 18 December 2026

[Boundary comparison](benchmarks/wide_view_20261222/earlier_methods.csv) on 83 reference crossings in 24 selected images. Bird’s-eye U-Net and YOLO11n segmentation each matched 83 with one extra. This measures tape location.

## 10 December 2026

[Original bend benchmark](benchmarks/lane_turn_detection/README.md) on 449 inputs with 256 labeled bend overlays. All 67 left-bend inputs came from mirroring right-bend footage.
