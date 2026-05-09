"""
frame_capture.py
────────────────
Pulls MJPEG frames from the smartphone (IP Webcam / EpocCam)
into a thread-safe queue for the vision pipeline.

Supports:
  • MJPEG over HTTP  (IP Webcam default)
  • RTSP via OpenCV  (set CAMERA_URL to rtsp://…)

Reconnects automatically with exponential back-off if the stream
drops (e.g. phone screen locked, Wi-Fi blip).
"""

import cv2
import logging
import threading
import time
import urllib.request
from queue import Queue, Full

import numpy as np

import config

logger = logging.getLogger(__name__)


class FrameCapture:
    """Thread-safe MJPEG / RTSP frame producer."""

    def __init__(self) -> None:
        self._q: Queue = Queue(maxsize=2)
        self._running   = False
        self._thread: threading.Thread | None = None
        self._ema_fps   = 0.0

    # ── Public API ───────────────────────────────────────────

    def start(self) -> None:
        self._running = True
        is_rtsp = config.CAMERA_URL.lower().startswith("rtsp")
        target  = self._rtsp_loop if is_rtsp else self._mjpeg_loop
        self._thread = threading.Thread(target=target, name="FrameCapture", daemon=True)
        self._thread.start()
        logger.info("FrameCapture started (%s) → %s",
                    "RTSP" if is_rtsp else "MJPEG", config.CAMERA_URL)

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=3.0)

    def read(self):
        """Non-blocking. Returns (True, frame) or (False, None)."""
        if self._q.empty():
            return False, None
        return True, self._q.get_nowait()

    @property
    def fps(self) -> float:
        return self._ema_fps

    # ── MJPEG loop ───────────────────────────────────────────

    def _mjpeg_loop(self) -> None:
        backoff = 1.0
        while self._running:
            try:
                logger.info("Connecting to MJPEG stream…")
                stream = urllib.request.urlopen(config.CAMERA_URL, timeout=10)
                logger.info("MJPEG stream connected.")
                backoff = 1.0
                buf    = b""
                t_prev = time.monotonic()

                while self._running:
                    chunk = stream.read(8192)
                    if not chunk:
                        break
                    buf += chunk
                    soi = buf.find(b"\xff\xd8")
                    eoi = buf.find(b"\xff\xd9", soi + 2)
                    if soi == -1 or eoi == -1:
                        # Keep buffer bounded
                        if len(buf) > 512_000:
                            buf = buf[-256_000:]
                        continue

                    jpg  = buf[soi: eoi + 2]
                    buf  = buf[eoi + 2:]
                    arr  = np.frombuffer(jpg, dtype=np.uint8)
                    frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if frame is None:
                        continue

                    self._push(frame)
                    now = time.monotonic()
                    dt  = now - t_prev
                    if dt > 0:
                        self._ema_fps = 0.9 * self._ema_fps + 0.1 / dt
                    t_prev = now

            except Exception as e:
                logger.error("MJPEG error: %s — retry in %.1fs", e, backoff)
                time.sleep(backoff)
                backoff = min(backoff * 2, 30.0)

    # ── RTSP loop (via OpenCV) ────────────────────────────────

    def _rtsp_loop(self) -> None:
        backoff = 1.0
        while self._running:
            try:
                cap = cv2.VideoCapture(config.CAMERA_URL, cv2.CAP_FFMPEG)
                if not cap.isOpened():
                    raise RuntimeError("Cannot open RTSP stream")
                logger.info("RTSP stream connected.")
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                backoff = 1.0
                t_prev  = time.monotonic()

                while self._running:
                    ok, frame = cap.read()
                    if not ok:
                        break
                    self._push(frame)
                    now = time.monotonic()
                    dt  = now - t_prev
                    if dt > 0:
                        self._ema_fps = 0.9 * self._ema_fps + 0.1 / dt
                    t_prev = now

                cap.release()
            except Exception as e:
                logger.error("RTSP error: %s — retry in %.1fs", e, backoff)
                time.sleep(backoff)
                backoff = min(backoff * 2, 30.0)

    def _push(self, frame: np.ndarray) -> None:
        """Resize and push, dropping oldest if queue full."""
        if (frame.shape[1] != config.FRAME_WIDTH or
                frame.shape[0] != config.FRAME_HEIGHT):
            frame = cv2.resize(frame, (config.FRAME_WIDTH, config.FRAME_HEIGHT))
        try:
            self._q.put_nowait(frame)
        except Full:
            try:
                self._q.get_nowait()
            except Exception:
                pass
            self._q.put_nowait(frame)
