# Autonomous Car | Wide-view lane detection

A Raspberry Pi 5 and IMX708 camera track two white tape boundaries on an indoor course. An Arduino Uno handles the motor interface. The latest experiment combines two lane detectors on recorded video.

[**Labeled comparisons**](benchmarks/hybrid_20261225/labeled/README.md) · [Results and code](benchmarks/hybrid_20261225/README.md) · [Last Pi run](benchmarks/hybrid_20261225/pi/README.md) · [Retraining](benchmarks/hybrid_20261225/RETRAINING.md) · [Test and change log](dir.md)

## Hybrid lane detection · 25 December 2026

**The combined detector recognized 189 of 199 reviewed views on a laptop CPU.** The camera saw right bends and straights. Physical left bends and hybrid performance on the Pi still need testing.

![Full-width camera and ground projections. U-Net says straight, sliding windows sees the bend, and the combined output is right.](benchmarks/hybrid_20261225/labeled/reviewed/hand-0005.jpg)

In this approach the lane runs straight near the camera and curves right farther ahead. The two branches use the same bird’s-eye geometry. One segments the tape with a compact U-Net. The other follows bright tape through eight sliding windows. Both fit quadratic curves and check the heading ahead. A confirmed bend takes priority over a straight vote. Opposing turns produce `UNCLEAR`.

| Detector | Reviewed right / 146 | Reviewed straight / 53 | Two-class macro F1 | Guided right / 67 |
|---|---:|---:|---:|---:|
| U-Net + look-ahead | 132 | 53 | 91.65% | 38 |
| Sliding windows + look-ahead | 134 | 51 | 92.20% | 48 |
| U-Net mask through sliding windows | 132 | 53 | 91.65% | 38 |
| Dual-mask look-ahead | 134 | 52 | 92.68% | 48 |
| **Combined decisions** | **136** | **53** | **93.92%** | **50** |

The combined method corrected four more views than either original branch, reaching **94.97% accuracy** on the reviewed set. All ten misses were right bends called straight. The U-Net tracker helped select these images, and all straights came from older crops. A separate, regularly sampled check on one hand-guided recording returned **50 right and 17 unclear**. See [a missed bend](benchmarks/hybrid_20261225/labeled/reviewed/drive-0005.jpg) and [an uncertain close view](benchmarks/hybrid_20261225/labeled/guided/hand-3234.jpg).

A separate 95-frame laptop test measured **14.39 FPS** for both branches together. [Full seven-method comparison](benchmarks/hybrid_20261225/README.md) · [Download the two-page PDF](benchmarks/hybrid_20261225/results/Joity_CPU_Detector_Comparison.pdf) · [Verify the scores](benchmarks/hybrid_20261225/src/fusion.py)

**Should I retrain?** Keep the current weights for now. The improvement came from combining decisions. Collect fresh left, right and straight recordings at the same camera setting first. Fine-tune only if the tape mask repeatedly misses visible markings. [Mask preparation and CPU training instructions](benchmarks/hybrid_20261225/RETRAINING.md)

## What ran on the Raspberry Pi · 22 December 2026

The full-width **640 × 360** camera view captures more of the floor than the earlier centre crop. The Pi projected the floor to **800 × 368**, used a **288 × 160** U-Net and ran YOLOv8n separately. The image below is a stationary camera check.

![Full-width Pi camera with two tape traces and the projected right bend](benchmarks/hybrid_20261225/pi/stationary.jpg)

The powered approach recorded **35 frames** and **2.574 seconds armed**. A likely false car detection ended the run before the turn was complete. [View all 35 original overlays](benchmarks/hybrid_20261225/pi/frames/README.md) · [See the final display and subsequent changes](benchmarks/hybrid_20261225/pi/README.md)

> **Bench safety.** The later saved configuration enabled automatic driving on boot, logged ordinary object boxes without braking for them, and had ultrasonic ranging disabled. Isolate motor power before bench work. The latest hybrid is an offline experiment under `benchmarks/`. The root controller and simulator below are the earlier implementation.

## Earlier results

### Wide-view U-Net results · 22 December 2026

The [track report and FAQ](benchmarks/wide_view_20261222/README.md) cover 9,575 recorded frames, 200 reviewed direction labels and a short powered approach. On three external clips, the tracker accepted no lane pairs in 1,439 frames. The report explains the camera and track differences and links to the CSV results. [Download the three-page PDF](benchmarks/wide_view_20261222/lane-results.pdf)

### White-tape bend detection benchmark

See the offline test of 449 saved camera frames, with a labelled gallery, per-frame results, and the exact preview code and camera inputs needed to rerun it. The report separates real right-bend footage from the mirrored left-bend check. [Bend detection benchmark](benchmarks/lane_turn_detection/README.md)

## Original controller and simulator

```
 Camera (IMX708) ─► lane.py ─┐
                             ├─► state_machine.py ─► controller.py ─► motor_link.py ─► Arduino ─► motors
 Camera ─► detect.py (YOLO) ─┘            (the brain)      (PD)          (serial)      (firmware)
                                                                            ▲
                                                                     recorder.py logs every run
```

## Layout

| Path | What it is | Runs on |
|---|---|---|
| `config.py` | Every tunable value, in one place | both |
| `pi/motor_link.py` | Serial driver: CRC-16 framing, 20 Hz heartbeat, `set(throttle, steer)` | Pi |
| `pi/teleop.py` | Keyboard drive (GUI or SSH terminal) | Pi |
| `perception/camera.py` | One camera API (Picamera2 / webcam / video file) | both |
| `perception/lane.py` | Lighting-adaptive lane detector (left/right slope-split fit) | both |
| `perception/detect.py` | Async YOLO — objects + stop signs, never blocks control | Pi |
| `perception/score_detector.py` | Offline lane-detector scoring | both |
| `control/controller.py` | PD steering + throttle shaping | both |
| `control/state_machine.py` | Driving brain: lane-follow / stop-sign / obstacle / U-turn | both |
| `control/autodrive.py` | Top-level loop that wires it all together | both |
| `tools/serial_check.py` | Prove the Pi ↔ Arduino link | Pi |
| `tools/test_crc.py` | Prove the CRC matches the firmware (no deps) | both |
| `tools/capture_frames.py` | Build the lane test set | both |
| `tools/recorder.py` | Record video + telemetry per run | both |
| `docs/` | Setup, protocol, hardware, architecture, and the 12-week roadmap PDF | — |

The Arduino firmware itself lives in your existing
`firmware/arduino_motor_controller/`. This project talks to it, unchanged (see
`docs/HARDWARE_SETUP.md` for the two recommended firmware tweaks).

## Simulator — develop with no hardware at all

`sim/` closes the loop with zero hardware: it renders a synthetic track from the
car's pose, runs the **real** perception / state machine / PD controller / serial
command path, and drives a vehicle model with the resulting motor commands.

```bash
python -m sim.run_sim                    # headless, prints a summary
python -m sim.run_sim --show             # watch it drive
python -m sim.run_sim --stop-sign        # test the stop-sign behaviour
python -m sim.run_sim --obstacle         # test the obstacle stop
python -m sim.run_sim --uturn-at 4       # test the U-turn
python -m sim.run_sim --brightness 1.6 --glare 0.5 --noise 0.2   # stress the lighting
python -m sim.run_sim --seconds 40 --save run.avi                # record a demo
```

Only the camera and the motors are synthetic — everything else is the code that
will run on the car. Use `--brightness/--glare/--noise` to test lighting
robustness; this is how the exposure-invariance bug in the on-track test was
found.

## Try it now, on the laptop (no hardware)

```bash
# 1. Prove the serial CRC matches the firmware — pure Python, no installs:
python tools/test_crc.py

# 2. Exercise the whole control stack against a simulated Arduino:
python -m pi.motor_link --sim
```

With `numpy`+`opencv` installed you can also run lane detection on your existing
images and replay clips:

```bash
python -m perception.lane "New/Negative100.jpg"
python -m control.autodrive --sim --source some_clip.mp4 --show --no-detect
```

## Bring-up order (see docs/SETUP.md for detail)

1. **Free the camera & deploy** — `tools/deploy.sh` copies this to the Pi and
   disables the old `cctv.service` that was hogging the camera.
2. **Prove the link** — plug the Arduino into the Pi's USB, then
   `python tools/serial_check.py`.
3. **First drive** — `python -m pi.teleop --term` (wheels lifted!).
4. **Perception** — `python tools/capture_frames.py`, then
   `python perception/score_detector.py --label` and `... score`.
5. **Autonomous** — `python -m control.autodrive --show`.

## Safety

- Every entry point DISARMs the motors on exit, Ctrl-C, and any exception.
- The Arduino watchdog stops the motors if the 20 Hz heartbeat lapses.
- Always do first drives with the **wheels off the ground**.
- Keep the physical E-stop in the motor-power path — software is the second layer.

See `docs/` for the full protocol, hardware notes, architecture, and roadmap.
