"""
pid_controller.py
─────────────────
Generic discrete PID for path-following steering correction.
"""

import time


class PIDController:
    def __init__(self, kp: float, ki: float, kd: float,
                 max_output: float = 100.0) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_output = max_output
        self._integral   = 0.0
        self._prev_error = 0.0
        self._prev_time  = time.monotonic()

    def update(self, error: float) -> float:
        now = time.monotonic()
        dt  = max(now - self._prev_time, 1e-4)
        self._prev_time = now

        p = self.kp * error

        self._integral += error * dt
        max_i = self.max_output / (self.ki + 1e-9)
        self._integral = max(-max_i, min(max_i, self._integral))
        i = self.ki * self._integral

        d = self.kd * (error - self._prev_error) / dt
        self._prev_error = error

        return max(-self.max_output, min(self.max_output, p + i + d))

    def reset(self) -> None:
        self._integral   = 0.0
        self._prev_error = 0.0
        self._prev_time  = time.monotonic()
