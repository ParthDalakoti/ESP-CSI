# ESP32 Wi-Fi CSI Motion Mesh

Camera-free motion detection from Wi-Fi signals (Channel State Information, CSI),
using 3 ESP32 boards and a home router.

Every board sends and receives, so each pair of boards forms a Wi-Fi "beam" across
the room. Each board also pings the router, which adds a beam from the router to
every board. With 3 boards that gives 6 beams. When someone moves through a beam,
its signal fluctuates and the dashboard marks it red.

Built on Espressif's [esp-csi](https://github.com/espressif/esp-csi) examples
(`csi_send`, `csi_recv`, `csi_recv_router`).

## Hardware tested
- 1 × ESP32 (D0WD-V3) on a CP2102 USB-serial board
- 2 × ESP32-S3 on their built-in USB port
- Any 2.4 GHz router (tested on an Airtel router, channel 6)

## Folders
| Folder | What it is |
|---|---|
| `csi_mesh_node/` | ESP-IDF firmware. The same firmware runs on every board. |
| `csi_motion_monitor/` | Python app that reads all boards over USB and serves a live dashboard on http://localhost:8000 |
| `server/` | Node.js server for Render. Boards send their motion levels to it over Wi-Fi (no computer needed); the website shows them live behind a password. |
| `render.yaml` | Render Blueprint for `server/` |

## 1. Flash the firmware (ESP-IDF v5.5)
```bash
cd csi_mesh_node
cp sdkconfig.wifi.example sdkconfig.wifi     # then type your router name and password in it

# ESP32
idf.py -B build_esp32 -D SDKCONFIG=sdkconfig.esp32 \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.wifi" set-target esp32 build
idf.py -B build_esp32 -D SDKCONFIG=sdkconfig.esp32 -p <PORT> flash

# ESP32-S3 on its built-in USB port
idf.py -B build_s3 -D SDKCONFIG=sdkconfig.s3 \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.usb_jtag;sdkconfig.wifi" set-target esp32s3 build
idf.py -B build_s3 -D SDKCONFIG=sdkconfig.s3 -p <PORT> flash
```
Without `sdkconfig.wifi` the boards skip the router and use channel 11 (3 beams instead of 6).

## 2. Run the dashboard
```bash
cd csi_motion_monitor
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python motion_monitor.py
```
Open http://localhost:8000 and keep the room still for 10 seconds while it calibrates.

## 3. Run without a computer (Render)
Each board works out its own motion levels and sends them to the server about 5 times per second
over `wss://`. The boards only need USB power.

1. On Render: **New → Blueprint**, pick this repository. It reads `render.yaml`.
   Enter a website password for `VIEW_PASSWORD` when asked.
2. After it deploys, copy `DEVICE_KEY` from the service's **Environment** page.
3. In `csi_mesh_node/sdkconfig.wifi` set:
   ```
   CONFIG_MESH_SERVER_URL="wss://<your-service>.onrender.com/ws/device"
   CONFIG_MESH_DEVICE_KEY="<DEVICE_KEY from Render>"
   ```
4. Rebuild and flash the boards (step 1). Open `https://<your-service>.onrender.com` and log in.

Server endpoints: `/ws/device` (boards, `Authorization: Bearer DEVICE_KEY`), `/ws/view` (dashboard,
login cookie), `/login`, `/healthz`. Optional `NODES_JSON` env var names the boards and places them on the map:
`{"a4:f0:0f:74:c9:30": {"name": "Door wall", "x": 0, "y": 2}, "router": {"name": "Router", "x": 2, "y": 0}}`

Run it locally: `cd server && npm install && DEVICE_KEY=... VIEW_PASSWORD=... node server.js`
(then use `ws://<computer-ip>:10000/ws/device` as the board URL).

## Serial output format
```
CSIA,<source MAC>,<P=board | R=router>,<seq>,<rssi>,<noise floor>,<64 amplitudes as 4-hex-digit values ×8>
SELF,<own MAC>,<chip>,<channel>,<router 0/1>,<CSI lines in last 2 s>,<dropped>
```

## Limits
This detects movement across beams. It cannot make an image of the room or "see" people.
The original ESP32 has no gain correction in Espressif's library, so its beams are noisier
than the ESP32-S3 beams.

## Licence
Apache-2.0, the same as Espressif's esp-csi, which this is based on.
