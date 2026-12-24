# Should I retrain the U-Net?

**Keep the current checkpoint for the next test.** The hybrid improved from 185 to 189 correct labels out of 199 by combining two direction decisions with unchanged weights. The ten remaining errors were right bends labeled straight. A direction error alone does not tell us which tape pixels the network missed.

| What the camera and overlay show | What to do |
|---|---|
| Both tape traces are correct but the label is wrong | Review the look-ahead distance, quadratic fit, temporal votes and reference label. |
| Tape disappears from the camera image | Check the mount and field of view. Retraining cannot recover unseen pixels. |
| Both boundaries shift together in the ground projection | Recheck the four calibration points and tape width for the mounted camera. |
| Visible tape is repeatedly missing from the predicted mask on new runs | Label those raw frames and fine-tune the segmentation model. Include difficult shadows and reflections. |
| A model car or stop sign is wrong | Evaluate the separate object detector. These classes are not U-Net tape targets. |

## First collect an unbiased test

Record physical left bends, right bends and long straights on the same full-width 640 × 360 camera. Include transitions, difficult lighting and empty backgrounds. Assign whole runs to training, validation or test **before** extracting images. Never put adjacent frames, mirrors or augmented copies from one recording into different splits. Keep test clips out of model and threshold selection.

The [gallery](labeled/README.md) has **direction labels**. The colored lines are predictions. Do not train segmentation on those overlays. For each raw frame, create a single-channel PNG of the same size. Mark all visible tape pixels on both boundaries as 255 and background as 0. Do not fill the road interior. Leave invisible tape unmarked. Empty scenes have all-zero masks.

## Original model and new training option

The earlier PyTorch SmallUnet used 240 training and 43 validation images, including 45 negatives. Bright-tape processing supplied the original masks. The model trained at 224 × 160 for ten epochs with AdamW, learning rate 0.0022, batch size 12, weighted binary cross-entropy plus Dice loss, brightness changes and random flips. The same checkpoint was exported at 288 × 160 for the wide projection. The [CPU record](results/resources.json) gives the ONNX checksum.

The optional [training script](src/train.py) is a new wide-camera recipe. It projects paired camera images and masks to the calibrated ground plane and trains at 288 × 160. It uses the same SmallUnet architecture, a lower default learning rate of 0.0002, and no random image augmentation. It does not reproduce the original training run.

From this benchmark directory, arrange PNG files like this. Use unique filenames across runs.

```text
tape_data/
  train/images/run01_0001.png
  train/masks/run01_0001.png
  val/images/run07_0001.png
  val/masks/run07_0001.png
```

Use a compatible Python environment with NumPy, OpenCV, CPU PyTorch and ONNX installed. This recipe was smoke-tested with Python 3.14, PyTorch 2.10, OpenCV 5.0 and ONNX 1.24. The script checks decoded duplicates, dimensions and binary mask values. Check split membership by recording yourself.

```bash
python -m pip install numpy opencv-python torch onnx
python src/train.py tape_data run01 --init unet_bird.pt --epochs 10 --batch 12
```

Supply your trusted PyTorch **state dictionary** to fine-tune. The ONNX inference file cannot be used as `--init`. Without a PyTorch checkpoint, omit `--init` to start from random weights and select the training schedule on validation data. The output folder must be new. It contains `best.pt`, `loss.csv`, `run.json` and `candidate.onnx`. The exporter checks OpenCV logits against PyTorch on one validation input. This is an export check, not an accuracy test.

```bash
python src/replay.py validation.avi run01/candidate.onnx validation_predictions.csv
```

Compare against the original model on identical validation runs. Measure tape IoU on manually checked masks, direction macro F1 including uncertain outputs as misses, false turns on straights, and inference time. Freeze the choice before opening the held-out test recordings. Keep the original model until a candidate improves the target errors on independent clips. Test camera-only on the Pi before considering any control changes.

The released helper passed a one-epoch synthetic smoke test. No benchmark scores are based on that smoke test. Training data, checkpoints and raw videos are not included.
