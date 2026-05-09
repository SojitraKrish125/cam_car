"""
main.py — Raspberry Pi 4 Edge Server
─────────────────────────────────────
Starts all subsystems and runs the main control loop.

Node topology:
  Smartphone (MJPEG/RTSP) → [this process] → ESP32 (UDP/WS/MQTT)

Run:
    python main.py
    python main.py --no-dashboard
    python main.py --no-display --protocol websocket

Ctrl-C for clean shutdown.
"""

import argparse
import logging
import signal
import sys
import time

import config
from command_sender  import create_sender
from dashboard       import push_frame, run_dashboard
from frame_capture   import FrameCapture
from navigation      import Navigation
from vision_pipeline import VisionPipeline

logging.basicConfig(
    level=getattr(logging, config.LOG_LEVEL, logging.INFO),
    format="%(asctime)s [%(name)-20s] %(levelname)s: %(message)s",
    handlers=[
        logging.StreamHandler(sys.stdout),
        logging.FileHandler(config.LOG_FILE),
    ],
)
logger = logging.getLogger("main")


def parse_args():
    p = argparse.ArgumentParser(description="IoT Bot — RPi Edge Server")
    p.add_argument("--no-dashboard", action="store_true")
    p.add_argument("--no-display",   action="store_true")
    p.add_argument("--protocol", default=None,
                   choices=["udp", "websocket", "mqtt"],
                   help="Override config.COMM_PROTOCOL")
    return p.parse_args()


def main():
    args = parse_args()
    if args.protocol:
        config.COMM_PROTOCOL = args.protocol

    logger.info("=== Distributed IoT Bot — Edge Server starting ===")
    logger.info("Camera : %s", config.CAMERA_URL)
    logger.info("ESP32  : %s:%d via %s", config.ESP32_IP,
                config.ESP32_PORT, config.COMM_PROTOCOL.upper())

    capture = FrameCapture()
    vision  = VisionPipeline()
    nav     = Navigation()
    sender  = create_sender()

    capture.start()
    sender.start()

    if not args.no_dashboard:
        run_dashboard(nav, capture)

    _running = [True]

    def _shutdown(sig, frame):
        logger.info("Shutdown received.")
        _running[0] = False

    signal.signal(signal.SIGINT,  _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    # Wait for first frame
    logger.info("Waiting for first camera frame…")
    deadline = time.monotonic() + 20.0
    while _running[0]:
        ok, _ = capture.read()
        if ok:
            break
        if time.monotonic() > deadline:
            logger.error(
                "Camera timeout — check smartphone IP Webcam is running "
                "and CAMERA_URL in config.py is correct."
            )
            break
        time.sleep(0.2)

    logger.info("Stream active — entering control loop.")
    target_period = 1.0 / config.STREAM_FPS

    try:
        while _running[0]:
            t0 = time.monotonic()

            ok, frame = capture.read()
            if not ok:
                time.sleep(0.005)
                continue

            draw = not args.no_display or not args.no_dashboard
            result = vision.process(frame, draw_debug=draw)

            cmd = nav.update(result)
            sender.send(cmd)

            if result.debug_frame is not None:
                push_frame(result.debug_frame)
                if not args.no_display:
                    import cv2
                    cv2.imshow("IoT Bot Vision", result.debug_frame)
                    key = cv2.waitKey(1) & 0xFF
                    if key == ord("q"):
                        break
                    elif key == ord("s"):
                        nav.halt()
                    elif key == ord("r"):
                        nav.resume()

            sleep_t = target_period - (time.monotonic() - t0)
            if sleep_t > 0:
                time.sleep(sleep_t)

    finally:
        logger.info("Shutting down…")
        from navigation import MotorCommand
        sender.send(MotorCommand.stop())
        sender.stop()
        capture.stop()
        try:
            import cv2
            cv2.destroyAllWindows()
        except Exception:
            pass
        logger.info("=== Edge server stopped ===")


if __name__ == "__main__":
    main()
