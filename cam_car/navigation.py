"""
navigation.py
─────────────
FSM that converts VisionResult into a MotorCommand sent to the ESP32.

States
──────
  FOLLOW_PATH     PID steering on path centroid
  AVOID_OBSTACLE  Timed detour — direction chosen by hemisphere analysis
  RECOVERING      Post-detour: creep forward until path re-acquired
  PATH_LOST       Path missing too long → hold stop
  STOPPED         Manual halt

Dual-hemisphere detour logic
────────────────────────────
  obstacle.clear_side tells us which side is unblocked.
  "left" clear  → turn LEFT first (away from right obstacle)
  "right" clear → turn RIGHT first
  "none" (both blocked, shouldn't happen) → default right
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

import config
from pid_controller  import PIDController
from vision_pipeline import VisionResult

logger = logging.getLogger(__name__)


class State(Enum):
    FOLLOW_PATH    = auto()
    AVOID_OBSTACLE = auto()
    RECOVERING     = auto()
    PATH_LOST      = auto()
    STOPPED        = auto()


@dataclass
class MotorCommand:
    """
    Normalised wheel speeds sent to ESP32.
    left / right: -100 (full reverse) … 0 … +100 (full forward)
    """
    left:  float = 0.0
    right: float = 0.0

    def to_dict(self) -> dict:
        return {"l": round(self.left, 1), "r": round(self.right, 1)}

    def to_bytes(self) -> bytes:
        """Compact 4-byte packet for UDP: 'L' sign byte + magnitude + 'R' + magnitude."""
        l_sign = 1 if self.left  >= 0 else 0
        r_sign = 1 if self.right >= 0 else 0
        l_mag  = min(255, int(abs(self.left)  * 2.55))
        r_mag  = min(255, int(abs(self.right) * 2.55))
        return bytes([l_sign, l_mag, r_sign, r_mag])

    @classmethod
    def stop(cls):
        return cls(0.0, 0.0)

    @classmethod
    def forward(cls, speed=None):
        s = speed or config.SPEED_FORWARD
        return cls(s, s)

    @classmethod
    def turn_left(cls, speed=None):
        s = speed or config.SPEED_TURN
        return cls(-s, s)

    @classmethod
    def turn_right(cls, speed=None):
        s = speed or config.SPEED_TURN
        return cls(s, -s)

    @classmethod
    def steer(cls, base: float, correction: float):
        return cls(base + correction, base - correction)


class Navigation:
    def __init__(self) -> None:
        self._pid   = PIDController(
            kp=config.PID_KP, ki=config.PID_KI,
            kd=config.PID_KD, max_output=config.PID_MAX_OUTPUT,
        )
        self._state             = State.FOLLOW_PATH
        self._path_last_seen    = time.monotonic()
        self._detour_step       = 0
        self._detour_step_start = 0.0
        self._detour_clear_side = "right"   # filled when detour begins
        self._recover_frames    = 0
        self.current_cmd        = MotorCommand.stop()
        self.telemetry: dict    = {}

    @property
    def state(self) -> State:
        return self._state

    def halt(self) -> None:
        self._transition(State.STOPPED)

    def resume(self) -> None:
        if self._state == State.STOPPED:
            self._transition(State.FOLLOW_PATH)
            self._pid.reset()

    def update(self, vision: VisionResult) -> MotorCommand:
        now = time.monotonic()
        if vision.path.detected:
            self._path_last_seen = now

        handlers = {
            State.FOLLOW_PATH:    self._follow,
            State.AVOID_OBSTACLE: self._avoid,
            State.RECOVERING:     self._recover,
            State.PATH_LOST:      self._path_lost,
            State.STOPPED:        self._stopped,
        }
        cmd = handlers[self._state](vision, now)
        self.current_cmd = cmd
        self._update_telemetry(vision, now)
        return cmd

    # ── State handlers ────────────────────────────────────────

    def _follow(self, v: VisionResult, now: float) -> MotorCommand:
        if v.obstacle.any_obstacle:
            logger.info("Obstacle L=%.2f%% R=%.2f%% clear=%s — detour",
                        v.obstacle.left.area_ratio * 100,
                        v.obstacle.right.area_ratio * 100,
                        v.obstacle.clear_side)
            self._detour_clear_side = v.obstacle.clear_side or "right"
            self._begin_detour()
            return MotorCommand.stop()

        if not v.path.detected:
            if now - self._path_last_seen > config.PATH_LOST_TIMEOUT:
                logger.warning("Path lost %.1fs — halting", config.PATH_LOST_TIMEOUT)
                self._transition(State.PATH_LOST)
            return MotorCommand.stop()

        correction = self._pid.update(v.path.error)
        return MotorCommand.steer(config.SPEED_FORWARD, correction)

    def _avoid(self, v: VisionResult, now: float) -> MotorCommand:
        elapsed = now - self._detour_step_start
        step    = self._detour_step
        clear   = self._detour_clear_side   # "left" or "right"

        # Turn toward the clear side first, then forward, then back, then fwd
        if step == 0:
            cmd = MotorCommand.turn_left() if clear == "left" else MotorCommand.turn_right()
            if elapsed >= config.DETOUR_TURN_S:
                self._next_step(now)
        elif step == 1:
            cmd = MotorCommand.forward(config.SPEED_AVOID)
            if elapsed >= config.DETOUR_SIDE_S:
                self._next_step(now)
        elif step == 2:
            cmd = MotorCommand.turn_right() if clear == "left" else MotorCommand.turn_left()
            if elapsed >= config.DETOUR_RETURN_S:
                self._next_step(now)
        elif step == 3:
            cmd = MotorCommand.forward(config.SPEED_AVOID)
            if elapsed >= config.DETOUR_FWD_S:
                logger.info("Detour done — entering RECOVERING")
                self._transition(State.RECOVERING)
                self._recover_frames = 0
                self._pid.reset()
            else:
                pass   # keep going
        else:
            cmd = MotorCommand.stop()

        return cmd if step <= 3 else MotorCommand.stop()

    def _recover(self, v: VisionResult, now: float) -> MotorCommand:
        if v.obstacle.any_obstacle:
            logger.info("Obstacle during recovery — re-detour")
            self._detour_clear_side = v.obstacle.clear_side or "right"
            self._begin_detour()
            return MotorCommand.stop()

        if v.path.detected:
            self._recover_frames += 1
            if self._recover_frames >= config.RECOVER_MIN_FRAMES:
                logger.info("Path recovered — FOLLOW_PATH")
                self._transition(State.FOLLOW_PATH)
                self._pid.reset()
        else:
            self._recover_frames = 0

        return MotorCommand.forward(config.SPEED_AVOID)

    def _path_lost(self, v: VisionResult, now: float) -> MotorCommand:
        if v.path.detected:
            logger.info("Path re-acquired.")
            self._transition(State.FOLLOW_PATH)
            self._pid.reset()
        return MotorCommand.stop()

    def _stopped(self, v: VisionResult, now: float) -> MotorCommand:
        return MotorCommand.stop()

    # ── Helpers ──────────────────────────────────────────────

    def _begin_detour(self) -> None:
        self._detour_step       = 0
        self._detour_step_start = time.monotonic()
        self._transition(State.AVOID_OBSTACLE)

    def _next_step(self, now: float) -> None:
        self._detour_step      += 1
        self._detour_step_start = now

    def _transition(self, s: State) -> None:
        if s != self._state:
            logger.info("FSM %s → %s", self._state.name, s.name)
        self._state = s

    def _update_telemetry(self, v: VisionResult, now: float) -> None:
        self.telemetry = {
            "state":       self._state.name,
            "path":        v.path.detected,
            "path_error":  round(v.path.error, 4) if v.path.detected else None,
            "obs_left":    round(v.obstacle.left.area_ratio,  4),
            "obs_right":   round(v.obstacle.right.area_ratio, 4),
            "clear_side":  v.obstacle.clear_side,
            "detour_step": self._detour_step if self._state == State.AVOID_OBSTACLE else None,
            "cmd_l":       self.current_cmd.left,
            "cmd_r":       self.current_cmd.right,
            "ts":          now,
        }
