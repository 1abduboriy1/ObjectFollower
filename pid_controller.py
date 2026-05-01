"""
pid_controller.py
-----------------
Discrete PID controller for pan-tilt servo error signals.

Each axis (x = pan, y = tilt) gets its own PIDController instance.

The output IS the signal a servo driver consumes:
    output = Kp*e + Ki*∑e*dt + Kd*(de/dt)

Your job (v2.0):
    - Tune Kp so the centroid stays close to center without oscillating.
    - Uncomment Ki / Kd lines and tune to remove steady-state error and
      damp overshoot.
"""

import time


class PIDController:
    """
    Single-axis discrete PID controller.

    Parameters
    ----------
    kp : float  Proportional gain  (start here — tune first)
    ki : float  Integral gain      (add after Kp is stable)
    kd : float  Derivative gain    (add last to damp overshoot)
    setpoint : float  Desired value (default 0 — we want error = 0)
    output_limits : tuple (min, max) — clamp output to servo range
    """

    def __init__(
        self,
        kp: float = 0.1,
        ki: float = 0.0,
        kd: float = 0.0,
        setpoint: float = 0.0,
        output_limits: tuple = (-1.0, 1.0),
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.output_limits = output_limits

        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_time = time.monotonic()

        # Anti-windup: clamp integral to half the output range
        self._integral_limit = abs(output_limits[1] - output_limits[0]) / 2.0

    # ------------------------------------------------------------------
    def reset(self):
        """Call when the tracker loses the object to prevent integral windup."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_time = time.monotonic()

    # ------------------------------------------------------------------
    def update(self, measurement: float) -> float:
        """
        Feed the current measured value; returns the controller output.

        Parameters
        ----------
        measurement : float
            Current pixel offset from frame center (negative = left/up).

        Returns
        -------
        float
            Controller output in [-1, 1] (or whatever output_limits say).
            Positive  → servo should move right / down.
            Negative  → servo should move left / up.
        """
        now = time.monotonic()
        dt = now - self._prev_time
        if dt <= 0:
            dt = 1e-6  # guard against zero-division on first call

        error = self.setpoint - measurement  # we want measurement → 0

        # ── P term ────────────────────────────────────────────────────
        p_term = self.kp * error

        # ── I term ────────────────────────────────────────────────────
        # TODO (v2.0): Uncomment after Kp is stable.
        # self._integral += error * dt
        # self._integral = max(-self._integral_limit,
        #                      min(self._integral_limit, self._integral))
        i_term = self.ki * self._integral   # = 0 until you tune Ki

        # ── D term ────────────────────────────────────────────────────
        # TODO (v2.0): Uncomment after Ki is stable.
        # derivative = (error - self._prev_error) / dt
        derivative = 0.0                    # = 0 until you tune Kd
        d_term = self.kd * derivative

        # ── Output ────────────────────────────────────────────────────
        output = p_term + i_term + d_term
        output = max(self.output_limits[0], min(self.output_limits[1], output))

        # Save state for next call
        self._prev_error = error
        self._prev_time = now

        return output

    # ------------------------------------------------------------------
    @property
    def terms(self) -> dict:
        """Return a snapshot of the last computed terms (for HUD display)."""
        return {
            "Kp": self.kp,
            "Ki": self.ki,
            "Kd": self.kd,
            "integral": self._integral,
        }