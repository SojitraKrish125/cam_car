# ================================================================
#  config.py — Distributed IoT Bot · Raspberry Pi Edge Server
#  All tunable parameters live here.  Touch nothing else to tune.
# ================================================================

# ── Node 1: Smartphone camera ────────────────────────────────
# Install "IP Webcam" (Android) or "EpocCam" (iOS).
# Start the server on the phone and set the URL here.
# Typical IP Webcam URL:  http://192.168.1.101:8080/video
# RTSP alternative:       rtsp://192.168.1.101:8080/h264_ulaw.sdp
CAMERA_URL   = "http://192.168.1.101:8080/video"
FRAME_WIDTH  = 640
FRAME_HEIGHT = 480
STREAM_FPS   = 20   # target processing FPS on RPi

# ── Node 3: ESP32 connection ─────────────────────────────────
ESP32_IP   = "192.168.1.200"   # static IP of the ESP32 (set in firmware)
ESP32_PORT = 4210               # UDP port (must match firmware)

# Communication protocol: "udp" | "websocket" | "mqtt"
# UDP is lowest latency for raw steering; use WS for reliability.
COMM_PROTOCOL = "udp"

# MQTT settings (only used if COMM_PROTOCOL = "mqtt")
MQTT_BROKER  = "192.168.1.1"   # usually your router IP
MQTT_PORT    = 1883
MQTT_TOPIC   = "bot/cmd"

# Command send rate (Hz) — independent of vision FPS
COMMAND_RATE = 20

# Watchdog: ESP32 stops motors if it receives no command for this long
WATCHDOG_MS = 500   # ms  (must match ESP32 firmware WATCHDOG_MS)

# ── Vision / Path detection (HSV) ────────────────────────────
# Tune with tune_hsv.py on a saved frame.
# Default: yellow floor tape
PATH_HSV_LOWER = (20, 80,  80)
PATH_HSV_UPPER = (35, 255, 255)

# Region of interest: only analyse bottom fraction for path
ROI_TOP_FRACTION = 0.55   # start at 55% of frame height

# Minimum contour area to be a valid path segment
PATH_MIN_AREA = 2000

# ── Dual-hemisphere obstacle detection ───────────────────────
# The frame is split into LEFT and RIGHT halves.
# Each hemisphere is checked for dark/unknown-colour obstacles.
# This gives direction information: which side to avoid.
OBS_HSV_LOWER  = (0,   0,   0)
OBS_HSV_UPPER  = (180, 60,  60)
OBS_AREA_RATIO = 0.05    # 5% of hemisphere area = obstacle trigger

# Vertical corridor checked for obstacles (top half of frame)
OBS_Y_FRACTION = (0.0, 0.50)

# ── PID controller ────────────────────────────────────────────
PID_KP = 0.50
PID_KI = 0.002
PID_KD = 0.10
PID_MAX_OUTPUT = 60   # clamp on integral windup

# ── Navigation / speed settings ──────────────────────────────
SPEED_FORWARD   = 65    # 0-100%
SPEED_TURN      = 55
SPEED_AVOID     = 50

# Detour (open-loop timed, right-hand rule)
DETOUR_TURN_S    = 0.55   # turn away
DETOUR_SIDE_S    = 1.10   # pass obstacle
DETOUR_RETURN_S  = 0.55   # turn back
DETOUR_FWD_S     = 0.70   # forward to re-find path

PATH_LOST_TIMEOUT  = 3.0   # seconds → STOPPED
RECOVER_MIN_FRAMES = 12    # frames of clear path before resuming

# ── Web dashboard ─────────────────────────────────────────────
DASHBOARD_HOST  = "0.0.0.0"
DASHBOARD_PORT  = 5000

# ── Logging ──────────────────────────────────────────────────
LOG_LEVEL = "INFO"    # DEBUG | INFO | WARNING | ERROR
LOG_FILE  = "bot.log"
