# CSI Motion Monitor

Detects movement in a room from Wi-Fi signals (CSI), with no camera.

- Sender: ESP32 running `examples/get-started/csi_send`
- Receivers: ESP32-S3 boards running `examples/get-started/csi_recv`

## Run
```bash
cd apps/csi_motion_monitor
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python motion_monitor.py          # finds all /dev/cu.usbmodem* receivers
```
Open http://localhost:8000 and keep the room still for the first 10 seconds while it calibrates.

## Options
- `-p PORT`: pick receiver ports by hand (repeat for each).
- `-s 2.0`: more sensitive. `-s 0.5`: less sensitive.
- `--log FILE`: where motion start/end events are saved (default `motion_log.csv`).

## How it works
Each receiver turns every packet into 64 subcarrier amplitudes. Over the last 50
packets (about 0.5 s) it measures how much each amplitude wobbles (standard
deviation divided by mean) and averages that into one "fluctuation" number.
Calibration records the normal fluctuation of the still room and sets the
threshold 50% above it. Anything above the threshold counts as motion.
