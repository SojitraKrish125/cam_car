"""
command_sender.py
─────────────────
Sends MotorCommand packets from the Raspberry Pi edge server
to the ESP32 hardware execution node.

Supports three transport protocols — set COMM_PROTOCOL in config.py:

  udp       Lowest latency (~1 ms LAN). Fire-and-forget.
            4-byte binary packet: [L_sign, L_mag, R_sign, R_mag]

  websocket Low-latency, reliable, easy to debug.
            JSON payload: {"l": 65.0, "r": -55.0}

  mqtt      Message-broker based. Good when ESP32 sleeps between commands.
            Topic: MQTT_TOPIC  Payload: JSON

All senders run a watchdog heartbeat at COMMAND_RATE Hz so the ESP32
knows the Pi is alive and won't apply its own watchdog timeout.
"""

from __future__ import annotations

import json
import logging
import socket
import threading
import time
from abc import ABC, abstractmethod
from typing import Optional

import config
from navigation import MotorCommand

logger = logging.getLogger(__name__)


# ── Abstract base ─────────────────────────────────────────────

class BaseSender(ABC):
    def __init__(self) -> None:
        self._lock    = threading.Lock()
        self._last_cmd: Optional[MotorCommand] = None
        self._running  = False
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._running = True
        self._connect()
        period = 1.0 / config.COMMAND_RATE
        self._thread = threading.Thread(
            target=self._heartbeat_loop, args=(period,),
            name="CmdSender", daemon=True,
        )
        self._thread.start()
        logger.info("%s sender started → %s:%d",
                    self.__class__.__name__, config.ESP32_IP, config.ESP32_PORT)

    def stop(self) -> None:
        self._running = False
        self.send(MotorCommand.stop())   # ensure robot stops
        time.sleep(0.05)
        self._disconnect()

    def send(self, cmd: MotorCommand) -> None:
        with self._lock:
            self._last_cmd = cmd
        self._transmit(cmd)

    def _heartbeat_loop(self, period: float) -> None:
        """Re-send last command at COMMAND_RATE Hz as heartbeat."""
        while self._running:
            t0 = time.monotonic()
            with self._lock:
                cmd = self._last_cmd
            if cmd is not None:
                try:
                    self._transmit(cmd)
                except Exception as e:
                    logger.warning("Heartbeat send failed: %s", e)
                    self._reconnect()
            elapsed = time.monotonic() - t0
            sleep_t = period - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)

    def _reconnect(self) -> None:
        try:
            self._disconnect()
        except Exception:
            pass
        time.sleep(1.0)
        try:
            self._connect()
        except Exception as e:
            logger.error("Reconnect failed: %s", e)

    @abstractmethod
    def _connect(self) -> None: ...
    @abstractmethod
    def _disconnect(self) -> None: ...
    @abstractmethod
    def _transmit(self, cmd: MotorCommand) -> None: ...


# ── UDP sender ────────────────────────────────────────────────

class UDPSender(BaseSender):
    """
    Sends 4-byte binary packets. Fastest option (~1 ms round-trip on LAN).
    Packet format: [L_sign(0/1), L_magnitude(0-255), R_sign, R_magnitude]
    where magnitude = abs(speed%) × 2.55 → 0-255 byte range.
    """

    def _connect(self) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1024)
        self._addr = (config.ESP32_IP, config.ESP32_PORT)

    def _disconnect(self) -> None:
        try:
            self._sock.close()
        except Exception:
            pass

    def _transmit(self, cmd: MotorCommand) -> None:
        self._sock.sendto(cmd.to_bytes(), self._addr)


# ── WebSocket sender ──────────────────────────────────────────

class WebSocketSender(BaseSender):
    """
    JSON over WebSocket. More reliable than UDP; adds ~2-5 ms.
    Requires:  pip install websocket-client
    ESP32 firmware must run a WebSocket server on port ESP32_PORT.
    """

    def _connect(self) -> None:
        import websocket   # type: ignore
        url = f"ws://{config.ESP32_IP}:{config.ESP32_PORT}/ws"
        self._ws = websocket.WebSocket()
        self._ws.connect(url, timeout=5)
        logger.info("WebSocket connected to %s", url)

    def _disconnect(self) -> None:
        try:
            self._ws.close()
        except Exception:
            pass

    def _transmit(self, cmd: MotorCommand) -> None:
        payload = json.dumps(cmd.to_dict())
        self._ws.send(payload)


# ── MQTT sender ───────────────────────────────────────────────

class MQTTSender(BaseSender):
    """
    Publish motor commands to MQTT broker.
    Requires:  pip install paho-mqtt
    ESP32 subscribes to MQTT_TOPIC via a broker (e.g. Mosquitto on the Pi).
    """

    def _connect(self) -> None:
        import paho.mqtt.client as mqtt   # type: ignore
        self._client = mqtt.Client(client_id="rpi-bot-server")
        self._client.connect(config.MQTT_BROKER, config.MQTT_PORT, keepalive=10)
        self._client.loop_start()
        logger.info("MQTT connected to %s:%d", config.MQTT_BROKER, config.MQTT_PORT)

    def _disconnect(self) -> None:
        try:
            self._client.loop_stop()
            self._client.disconnect()
        except Exception:
            pass

    def _transmit(self, cmd: MotorCommand) -> None:
        payload = json.dumps(cmd.to_dict())
        self._client.publish(config.MQTT_TOPIC, payload, qos=0)


# ── Factory ───────────────────────────────────────────────────

def create_sender() -> BaseSender:
    proto = config.COMM_PROTOCOL.lower()
    if proto == "udp":
        return UDPSender()
    elif proto == "websocket":
        return WebSocketSender()
    elif proto == "mqtt":
        return MQTTSender()
    else:
        raise ValueError(f"Unknown COMM_PROTOCOL: {config.COMM_PROTOCOL!r}. "
                         "Use 'udp', 'websocket', or 'mqtt'.")
