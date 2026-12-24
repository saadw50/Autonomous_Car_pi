# Last documented Pi configuration and run

[Hybrid comparison](../README.md) · [All 35 overlays](frames/README.md) · [Archived frame timeline](../../wide_view_20261222/approach.csv) · [Change log](../../../dir.md)

These are Raspberry Pi 5 records from **22 December 2026**. The later hybrid comparison ran on a laptop.

## Wide camera and stationary check

The IMX708 changed from a centre crop to the full 4608 × 2592 sensor area, using 2304 × 1296 sensor mode and a 640 × 360 output. The wider field of view keeps more floor on both sides. The stationary test saw both tape edges in 172 frames and returned 171 right labels and one unclear. The motor connection was simulated.

![Recorded stationary full-width Pi preview, camera at left and bird’s-eye projection at right](stationary.jpg)

## Powered approach, 13:51:53

The driver used `unet-wide`, a 0.24 s steering smoothing time constant, and YOLOv8n at 320 pixels with a target of four checks per second. The [run report](drive.json) records **2.574 s armed**, 35 processed frames, no estimated edges, and an acknowledged disarm. The live output was 17 right, 13 straight and five unclear. The recording ends before the turn is complete.

![Original on-car overlay from powered frame 24 showing two observed tapes](frames/024.png)

## Why the run stopped

The final display shows a car box at 51% confidence over the track. No distinct model car is visible there. This appears to be a false positive. The object image was about 0.20 s older than the lane frame.

![Last Pi display with a likely false car detection over the tape](last-display.jpg)

## Code and settings changed after the run

The saved service readback listed the `observe_20261222` release and `50-observe-objects.conf`. The earlier overrides selected the full-width U-Net and the desktop display. The following changes describe that recorded deployment. The root controller in this repository is an earlier version.

| Component in the Pi release | Recorded change |
|---|---|
| `control/autodrive.py` and `control/state_machine.py` | `--observe-objects` displays and logs ordinary detections without requesting a brake. STOP-sign handling stays separate. |
| `tools/desktop_view.py` and `tools/desktop_feed.py` | The lane panel and the detector’s original source image are displayed separately. Check freshness before interpreting either. |
| `control/autodrive.py` | The observation setting also changes which detection events end a timed capture. |
| Service overrides and firmware readback | Continuous driving remained enabled at boot. The saved lane-only Uno build had ultrasonic ranging disabled. |

The [later disarmed inspection](display-check.json) returned 63 unclear frames and no usable pair. No powered run here validates that later setting.

> **Before bench work, isolate motor power.** The saved service could arm on reboot. Ordinary object boxes did not brake in this mode and there was no ultrasonic range protection. Closing the display does not disarm the car.
