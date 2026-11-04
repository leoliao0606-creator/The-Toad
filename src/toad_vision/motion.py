"""Source-image motion estimates kept separate from target selection and control."""

from copy import deepcopy
import math
from numbers import Integral, Real

import numpy as np


class TargetMotion:
    """Estimate selected-target velocity in pixels per source-video second.

    Position spread is a model standard deviation, not calibrated error. This
    memory-only four-state model never establishes identity or physical speed.
    """

    def __init__(self, prediction_horizon_ms=500):
        prediction_horizon_ms = self._number(prediction_horizon_ms)
        if not 0 < prediction_horizon_ms <= 500:
            raise ValueError("Prediction horizon must be in (0, 500] milliseconds")
        self.prediction_horizon_ms = float(prediction_horizon_ms)
        self.reset()

    def reset(self):
        """Forget the selected target and all motion history."""
        self._state = None
        self._covariance = None
        self._timestamp_ms = None
        self._last_observed_ms = None
        self._observations = 0
        self._target = None
        self._expired_reason = None
        self._key = None
        self._frame_size = None
        self._last_update_ms = None
        self._cached_result = None
        self._measurement_std = 2.0
        self._acceleration_std = 20.0
        self._initial_velocity_std = 1000.0

    @property
    def metadata(self):
        """Return detached, JSON-safe settings for reproducible run metadata."""
        return {
            "model": "constant_velocity_kalman",
            "coordinate_system": "source_image_pixels",
            "prediction_horizon_ms": self.prediction_horizon_ms,
            "min_observations": 3,
            "measurement_std_px": self._measurement_std,
            "acceleration_std_px_s2": self._acceleration_std,
            "initial_velocity_std_px_s": self._initial_velocity_std,
            "velocity_initialization": "finite difference of first two distinct observations",
            "frame_size": list(self._frame_size) if self._frame_size else None,
            "noise_assumptions_calibrated": False,
            "noise_scaling": {
                "measurement_std": "max(2 px, source diagonal * 0.002)",
                "acceleration_std": "max(20 px/s^2, source diagonal * 0.5)",
                "initial_velocity_std": "max(1000 px/s, source diagonal)",
            },
            "jump_reset": {
                "frame_diagonal_fraction": .25,
                "innovation_std_multiplier": 8,
                "calibrated": False,
            },
        }

    def _result(self, status, reason, *, center=None, age=None, publish=False):
        if self._state is not None and (
            not np.isfinite(self._state).all() or not np.isfinite(self._covariance).all()
        ):
            raise ValueError("Motion state is not numerically finite")
        velocity = self._state[2:] if publish else None
        result = {
            "status": status,
            "reason": reason,
            "center_px": None if center is None else [float(v) for v in center],
            "velocity_px_s": None if velocity is None else [float(v) for v in velocity],
            "speed_px_s": None if velocity is None else float(math.hypot(*velocity)),
            "spread_px": None if center is None else [
                float(math.sqrt(max(0, self._covariance[index, index])))
                for index in (0, 1)
            ],
            "age_ms": age,
            "track_id": self._target["track_id"] if self._target else None,
            "identity_id": self._target["identity_id"] if self._target else None,
            "label": self._target["label"] if self._target else None,
            "model": "constant_velocity_kalman",
            "coordinate_system": "source_image_pixels",
            "prediction_horizon_ms": self.prediction_horizon_ms,
            "physical_speed_m_s": None,
            "control_eligible": False,
        }
        if status == "observed" and publish:
            result["filtered_center_px"] = [float(x) for x in self._state[:2]]
            result["estimate_timestamp_ms"] = float(self._timestamp_ms)
        if self._target and self._target.get("logical_target_id") is not None:
            result["logical_target_id"] = self._target["logical_target_id"]
        return result

    def update(self, timestamp_ms, selected, frame_size):
        """Consume one optional source-coordinate observation at video time.

        Invalid input clears history and raises ValueError. A backward time or
        source-size change starts fresh; a repeated frame adds no observation.
        Continuity uses an explicit logical target, appearance ID or track ID.
        """
        try:
            timestamp_ms, selected, frame_size = self._validate_inputs(
                timestamp_ms, selected, frame_size)
        except ValueError:
            self.reset()
            raise
        if (selected is not None and selected["track_id"] is None
                and selected["identity_id"] is None and selected.get("logical_target_id") is None):
            self.reset()
            self._target = selected
            self._frame_size = frame_size
            self._configure_noise()
            self._last_update_ms = timestamp_ms
            result = self._result("unavailable", "missing_target_identity")
            self._cached_result = deepcopy(result)
            return result
        key = None
        if selected is not None:
            identity = selected.get("identity_id")
            logical = selected.get("logical_target_id")
            if logical is not None:
                key = (selected["label"], "logical", logical)
            else:
                key = (selected["label"], "identity", identity) if identity is not None else (
                    selected["label"], "track", selected["track_id"])
        restart_reason = None
        if self._last_update_ms is not None and timestamp_ms < self._last_update_ms:
            self.reset()
            restart_reason = "timestamp_reversed"
        elif self._frame_size is not None and frame_size != self._frame_size:
            self.reset()
            restart_reason = "frame_size_changed"
        elif key is not None and self._key is not None and key != self._key:
            self.reset()
            restart_reason = "target_changed"
        if timestamp_ms == self._last_update_ms:
            return deepcopy(self._cached_result)
        self._frame_size = frame_size
        self._configure_noise()
        if key is not None:
            self._key = key
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                result = self._consume(timestamp_ms, selected, frame_size, restart_reason)
        except (FloatingPointError, OverflowError, ZeroDivisionError,
                np.linalg.LinAlgError, ValueError) as exc:
            self.reset()
            raise ValueError("Motion time span or coordinates are numerically unusable") from exc
        self._last_update_ms = timestamp_ms
        self._cached_result = deepcopy(result)
        return result

    @staticmethod
    def _number(value):
        if isinstance(value, bool) or not isinstance(value, Real):
            raise ValueError("Motion values must be finite real numbers")
        try:
            value = float(value)
        except (ValueError, TypeError, OverflowError) as exc:
            raise ValueError("Motion values must be finite real numbers") from exc
        if not math.isfinite(value):
            raise ValueError("Motion values must be finite real numbers")
        return value

    @classmethod
    def _vector(cls, value, size):
        try:
            values = tuple(value)
        except TypeError as exc:
            raise ValueError("Motion coordinates must be numeric sequences") from exc
        if len(values) != size:
            raise ValueError(f"Motion coordinates must contain {size} values")
        return [cls._number(item) for item in values]

    @classmethod
    def _validate_inputs(cls, timestamp_ms, selected, frame_size):
        timestamp_ms = cls._number(timestamp_ms)
        if timestamp_ms < 0:
            raise ValueError("Video timestamp must be nonnegative milliseconds")
        try:
            frame_size = tuple(frame_size)
        except TypeError as exc:
            raise ValueError("Source frame size must contain width and height") from exc
        if len(frame_size) != 2 or any(
            isinstance(value, bool) or not isinstance(value, Integral)
            or not 0 < value <= 2 ** 31 - 1 for value in frame_size
        ):
            raise ValueError("Source dimensions must be positive 32-bit integers")
        frame_size = tuple(int(value) for value in frame_size)
        if selected is None:
            return timestamp_ms, None, frame_size
        if not isinstance(selected, dict):
            raise ValueError("Selected observation must be a detection dictionary")
        center = cls._vector(selected.get("center_px"), 2)
        bbox = cls._vector(selected.get("bbox"), 4)
        if not (0 <= center[0] < frame_size[0] and 0 <= center[1] < frame_size[1]):
            raise ValueError("Observed center must lie inside the source frame")
        if bbox[0] >= bbox[2] or bbox[1] >= bbox[3]:
            raise ValueError("Observed bounding box must have positive size")
        label = selected.get("label")
        if not isinstance(label, str) or not label.strip():
            raise ValueError("Selected target label must be a nonempty string")
        confidence = cls._number(selected.get("confidence"))
        if not 0 <= confidence <= 1:
            raise ValueError("Selected confidence must be in [0, 1]")
        result = {"center_px": center, "label": label}
        logical = selected.get("logical_target_id")
        if logical is not None:
            if not isinstance(logical, str) or not logical.strip() or len(logical) > 100:
                raise ValueError("Logical target ID must be a nonempty string of at most 100 characters")
            result["logical_target_id"] = logical
        for name in ("track_id", "identity_id"):
            value = selected.get(name)
            if value is not None and (
                isinstance(value, bool) or not isinstance(value, Integral) or value < 0
            ):
                raise ValueError("Selected IDs must be nonnegative integers or None")
            result[name] = None if value is None else int(value)
        return timestamp_ms, result, frame_size

    def _configure_noise(self):
        # These source-size heuristics are assumptions, not measured uncertainty.
        diagonal = math.hypot(*self._frame_size)
        self._measurement_std = max(2.0, diagonal * .002)
        self._acceleration_std = max(20.0, diagonal * .5)
        self._initial_velocity_std = max(1000.0, diagonal)

    def _consume(self, timestamp_ms, selected, frame_size, restart_reason):
        age = (None if self._last_observed_ms is None
               else timestamp_ms - self._last_observed_ms)
        if age is not None and age > self.prediction_horizon_ms:
            self._state = None
            self._covariance = None
            self._observations = 0
            self._expired_reason = "observation_gap_exceeded"
            restart_reason = self._expired_reason
        if selected is None:
            if self._expired_reason:
                return self._result("expired", self._expired_reason, age=age)
            if self._state is None:
                return self._result("unavailable", restart_reason or "no_selected_target")
            if self._observations < 3:
                return self._result("unavailable", "insufficient_observations", age=age)
            if self._target["label"] != "sports ball":
                return self._result("unavailable", "prediction_requires_sports_ball", age=age)
            observed_state = self._state, self._covariance, self._timestamp_ms
            self._predict(timestamp_ms)
            x, y = self._state[:2]
            width, height = frame_size
            if not (0 <= x < width and 0 <= y < height):
                self._expired_reason = "predicted_center_outside_frame"
                self._state = None
                self._covariance = None
                self._observations = 0
                return self._result("expired", self._expired_reason, age=age)
            result = self._result("predicted", "short_gap_prediction",
                                  center=self._state[:2], age=age, publish=True)
            # Forecasts never become measurements. Always propagate from the
            # last actual update, so refresh frequency cannot change the model.
            self._state, self._covariance, self._timestamp_ms = observed_state
            return result
        center = np.asarray(selected["center_px"], dtype=float)
        if self._state is None:
            self._initialize(center)
        elif self._observations == 1:
            # Bootstrap velocity from two distinct actual measurements. Their
            # shared position noise also creates position/velocity covariance.
            dt = (timestamp_ms - self._last_observed_ms) / 1000
            velocity = (center - self._state[:2]) / dt
            self._state = np.array([*center, *velocity], dtype=float)
            variance = self._measurement_std ** 2
            self._covariance = np.eye(4) * variance
            self._covariance[2:, 2:] *= 2 / (dt * dt)
            self._covariance[:2, 2:] = np.eye(2) * variance / dt
            self._covariance[2:, :2] = self._covariance[:2, 2:].T
        else:
            self._predict(timestamp_ms)
            variance = self._measurement_std ** 2
            innovation = self._covariance[:2, :2] + np.eye(2) * variance
            # A generic discontinuity guard, not a physical speed limit or an
            # identity test. A large residual restarts warmup on the same ID.
            residual_center = center - self._state[:2]
            threshold = max(math.hypot(*frame_size) * .25,
                            math.sqrt(float(np.linalg.eigvalsh(innovation)[-1])) * 8)
            if self._observations >= 3 and math.hypot(*residual_center) > threshold:
                self._initialize(center)
                self._observations = 0
                restart_reason = "measurement_jump"
            else:
                gain = np.linalg.solve(innovation, self._covariance[:2, :]).T
                self._state += gain @ residual_center
                residual = np.eye(4)
                residual[:, :2] -= gain
                self._covariance = (residual @ self._covariance @ residual.T
                                    + gain @ gain.T * variance)
        self._target = selected
        self._timestamp_ms = self._last_observed_ms = timestamp_ms
        self._expired_reason = None
        self._observations = min(3, self._observations + 1)
        ready = self._observations >= 3
        return self._result("observed" if ready else "warming_up",
                            "observation" if ready else restart_reason or "insufficient_observations",
                            center=center, age=0, publish=ready)

    def _initialize(self, center):
        self._state = np.array([*center, 0, 0], dtype=float)
        self._covariance = np.diag([
            self._measurement_std ** 2, self._measurement_std ** 2,
            self._initial_velocity_std ** 2, self._initial_velocity_std ** 2,
        ])

    def _predict(self, timestamp_ms):
        dt = (timestamp_ms - self._timestamp_ms) / 1000
        transition = np.eye(4)
        transition[0, 2] = transition[1, 3] = dt
        acceleration = np.array([[dt * dt / 2, 0], [0, dt * dt / 2],
                                 [dt, 0], [0, dt]])
        self._state = transition @ self._state
        self._covariance = (transition @ self._covariance @ transition.T
                            + acceleration @ acceleration.T * self._acceleration_std ** 2)
        self._timestamp_ms = timestamp_ms
