# Distributed IoT Vision-Based Autonomous Logistics Robot

**3-node decoupled architecture:**
`Smartphone (camera) → Raspberry Pi 4 (edge compute) → ESP32 (hardware actuation)`

---

## Repository Structure

```
iot-bot/
├── rpi_server/                      ← Runs on Raspberry Pi 4
│   ├── main.py                      ← Entry point
│   ├── config.py                    ← All parameters (start here)
│   ├── frame_capture.py             ← Pulls MJPEG/RTSP from smartphone
│   ├── vision_pipeline.py           ← OpenCV + dual-hemisphere obstacle detect
│   ├── pid_controller.py            ← PID steering
│   ├── navigation.py                ← FSM + MotorCommand generation
│   ├── command_sender.py            ← UDP / WebSocket / MQTT to ESP32
│   ├── dashboard.py                 ← Flask web UI
│   ├── tune_hsv.py                  ← Colour calibration tool
│   └── requirements.txt
└── esp32_firmware/
    └── bot_firmware.ino             ← Arduino firmware for ESP32
```

---

## Bill of Materials

| Component | Notes |
|-----------|-------|
| Raspberry Pi 4 (2 GB+) | Runs as a fixed edge server or can be chassis-mounted |
| Smartphone (Android/iOS) | Any recent phone; install IP Webcam (free) |
| ESP32 Dev Module | 30-pin variant works; WROOM-32 preferred |
| L298N Motor Driver | Classic H-bridge module |
| 2-Wheel Robot Chassis | Differential-drive with 2 × DC motors |
| 18650 Li-ion cells (×2–3) or 3S LiPo | Powers ESP32 + L298N on the chassis |
| Power bank (5V 2A+) | Powers Raspberry Pi if used stationary |

---

## Wiring

### ESP32 → L298N

```
ESP32 GPIO   L298N Pin   Purpose
───────────────────────────────────────────
GPIO 25   →  ENA         Left motor PWM
GPIO 26   →  IN1         Left direction A
GPIO 27   →  IN2         Left direction B
GPIO 14   →  ENB         Right motor PWM
GPIO 12   →  IN3         Right direction A
GPIO 13   →  IN4         Right direction B
GND       →  GND         Common ground
```

Battery (11.1 V / 12 V) connects to L298N +12V and GND.
L298N 5V output → ESP32 VIN (if L298N has onboard 5V regulator, jumper in).

---

## Node 1 Setup — Smartphone

1. Install **IP Webcam** (Android — free, Google Play) or **EpocCam** (iOS).
2. Open the app → tap **Start server**.
3. The app displays a URL like `http://192.168.1.101:8080`.
4. On your browser, verify you can see video at that URL.
5. Full stream URL to put in `config.py`:
   ```
   CAMERA_URL = "http://192.168.1.101:8080/video"
   ```
   For RTSP (lower latency, requires OpenCV with FFMPEG):
   ```
   CAMERA_URL = "rtsp://192.168.1.101:8080/h264_ulaw.sdp"
   ```
6. Keep the phone plugged in (it streams 24/7 during operation).

---

## Node 3 Setup — ESP32 Firmware

### Arduino IDE

1. Open `esp32_firmware/bot_firmware.ino`
2. **Board Manager**: install **esp32 by Espressif** (≥ 2.0.0)
3. Select **Tools → Board → ESP32 Dev Module**
4. Install libraries (Tools → Manage Libraries):
   - `ArduinoJson` by Bblanchon (≥ 6.x)
   - `ArduinoWebsockets` by Gil Maimon ← only if using WebSocket mode
   - `PubSubClient` by knolleary ← only if using MQTT mode
5. Set your Wi-Fi credentials in the sketch
6. Choose protocol — uncomment exactly one at the top of the file:
   ```cpp
   #define PROTOCOL_UDP        // ← recommended (lowest latency)
   // #define PROTOCOL_WEBSOCKET
   // #define PROTOCOL_MQTT
   ```
7. Set the static IP (must match `config.py`):
   ```cpp
   IPAddress STATIC_IP(192, 168, 1, 200);
   ```
8. Upload. Open Serial Monitor at 115200 — confirm IP printed.

---

## Node 2 Setup — Raspberry Pi Edge Server

```bash
# Install system dependencies
sudo apt update && sudo apt install -y python3-pip git

# Clone / copy project
cd ~/iot-bot/rpi_server

# Install Python packages
pip3 install -r requirements.txt --break-system-packages

# Edit config
nano config.py   # set CAMERA_URL and ESP32_IP
```

### Calibrate path colour

```bash
# With live stream:
python tune_hsv.py

# With a saved frame:
python tune_hsv.py --image frame.jpg
```

Drag trackbars until only the floor tape is white. Press **'s'** to print
the values, then paste them into `config.py` as `PATH_HSV_LOWER/UPPER`.

### Run the edge server

```bash
# Full interactive mode (local display + web dashboard)
python main.py

# Headless (no monitor — access dashboard at http://<pi-ip>:5000)
python main.py --no-display

# Override protocol at runtime
python main.py --protocol websocket
```

---

## Auto-start on RPi Boot

```ini
# /etc/systemd/system/iot-bot.service
[Unit]
Description=IoT Bot Edge Server
After=network-online.target
Wants=network-online.target

[Service]
User=pi
WorkingDirectory=/home/pi/iot-bot/rpi_server
ExecStart=/usr/bin/python3 main.py --no-display
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```

```bash
sudo cp iot-bot.service /etc/systemd/system/
sudo systemctl enable --now iot-bot
journalctl -fu iot-bot
```

---

## Communication Protocol Comparison

| Protocol | Latency | Reliability | Ease of debug | Install |
|----------|---------|-------------|---------------|---------|
| UDP | ~1 ms | Fire-and-forget (ok for 20 Hz) | Medium | None |
| WebSocket | ~3–5 ms | Reliable, ordered | Easy (browser) | `pip install websocket-client` + `ArduinoWebsockets` |
| MQTT | ~5–15 ms | Reliable, broker-based | Easy (MQTT explorer) | `pip install paho-mqtt` + Mosquitto on Pi + `PubSubClient` |

**Recommendation:** Start with **UDP**. Switch to WebSocket if you experience
command loss. Use MQTT only if you add a broker for multi-bot orchestration.

---

## Dual-Hemisphere Obstacle Detection Explained

The forward camera view is split vertically into a **left hemisphere** and a
**right hemisphere**. Each is independently analysed:

```
┌────────────────────────────────────┐
│  LEFT hemisphere  │ RIGHT hemisphere│   ← obstacle detection zone (top 50%)
├───────────────────┴─────────────────┤
│                                     │   ← ROI for path detection (bottom 45%)
└─────────────────────────────────────┘
```

If an obstacle appears in the **right** hemisphere → the clear side is **left**
→ the detour turns left first.

This gives the robot directional intelligence without any distance sensor — pure
monocular vision deciding which way to go.

---

## PID Tuning Guide

| Symptom | Fix |
|---------|-----|
| Robot weaves / oscillates | Reduce `PID_KP` or increase `PID_KD` |
| Slow to centre on path | Increase `PID_KP` |
| Consistently off-centre | Increase `PID_KI` |
| Overshoots and hunts | Increase `PID_KD` |

---

## Troubleshooting

| Problem | Checklist |
|---------|-----------|
| "Camera timeout" | Phone IP Webcam running? URL correct in `config.py`? Same Wi-Fi? |
| ESP32 motors don't move | Serial monitor shows IP? Check wiring. Check `STATIC_IP` matches `ESP32_IP`. |
| Robot spins in circles | Swap IN1↔IN2 for one motor or swap IN3↔IN4 |
| Path not detected | Run `tune_hsv.py` under your lighting conditions |
| High CPU on Pi | Lower `STREAM_FPS`; use `--no-display`; reduce `FRAME_WIDTH` |
| MQTT not working | Install Mosquitto: `sudo apt install mosquitto mosquitto-clients -y` |

---

## Extending This Project

### Multi-robot control
One Raspberry Pi edge server → multiple ESP32 bots. Add a `robot_id` field to
the UDP/JSON command and route commands per MAC address or static IP.

### Server-side path planning (true AGV)
Replace the camera stream with a facility overhead camera. The RPi tracks
multiple bots from above and issues individualised navigation commands — true
central-brain architecture for warehouse AGVs.

### Inspection mode
Add a second HSV mask in `vision_pipeline.py` for rust/crack colours and flag
anomalies via MQTT to a monitoring dashboard.

---

## Licence

MIT — free for academic, personal, and commercial use with attribution.
