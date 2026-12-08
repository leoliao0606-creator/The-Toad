"""LSM6DS3TR-C readings and lever-arm acceleration compensation."""

from __future__ import annotations

from dataclasses import dataclass
import time
from collections.abc import Callable, Iterator, Sequence
from typing import Any


@dataclass(frozen=True)
class IMUReading:
    """A timestamped raw and compensated IMU sample."""

    timestamp: float
    acceleration: tuple[float, float, float]
    angular_velocity: tuple[float, float, float]
    angular_acceleration: tuple[float, float, float]
    true_acceleration: tuple[float, float, float]
    dt: float


def _vector3(values: Sequence[float], name: str) -> tuple[float, float, float]:
    if len(values) != 3:
        raise ValueError(f"{name} must contain exactly three values")
    result = tuple(float(value) for value in values)
    if not all(value == value and abs(value) != float("inf") for value in result):
        raise ValueError(f"{name} must contain only finite numbers")
    return result


def compensate_acceleration(
    acceleration: Sequence[float],
    angular_velocity: Sequence[float],
    angular_acceleration: Sequence[float],
    displacement: Sequence[float] = (0.05, 0.0, -0.02),
) -> tuple[float, float, float]:
    """Remove tangential and centripetal acceleration from a measured vector."""

    ax, ay, az = _vector3(acceleration, "acceleration")
    wx, wy, wz = _vector3(angular_velocity, "angular_velocity")
    alx, aly, alz = _vector3(angular_acceleration, "angular_acceleration")
    rx, ry, rz = _vector3(displacement, "displacement")

    tangential = (
        aly * rz - alz * ry,
        alz * rx - alx * rz,
        alx * ry - aly * rx,
    )

    omega_cross_r = (
        wy * rz - wz * ry,
        wz * rx - wx * rz,
        wx * ry - wy * rx,
    )
    centripetal = (
        wy * omega_cross_r[2] - wz * omega_cross_r[1],
        wz * omega_cross_r[0] - wx * omega_cross_r[2],
        wx * omega_cross_r[1] - wy * omega_cross_r[0],
    )

    return (
        ax - tangential[0] - centripetal[0],
        ay - tangential[1] - centripetal[1],
        az - tangential[2] - centripetal[2],
    )


class LeverArmCompensator:
    """Stateful lever-arm compensation for timestamped sensor samples."""

    def __init__(
        self,
        displacement: Sequence[float] = (0.05, 0.0, -0.02),
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.displacement = _vector3(displacement, "displacement")
        self.clock = clock
        self._previous_gyro: tuple[float, float, float] | None = None
        self._previous_time: float | None = None

    def reset(self) -> None:
        self._previous_gyro = None
        self._previous_time = None

    def update(
        self,
        acceleration: Sequence[float],
        angular_velocity: Sequence[float],
        timestamp: float | None = None,
    ) -> IMUReading:
        """Add a sample and return raw and compensated values."""

        acceleration = _vector3(acceleration, "acceleration")
        angular_velocity = _vector3(angular_velocity, "angular_velocity")
        current_time = self.clock() if timestamp is None else float(timestamp)
        if not current_time == current_time or abs(current_time) == float("inf"):
            raise ValueError("timestamp must be finite")

        if self._previous_gyro is None or self._previous_time is None:
            dt = 0.0
            angular_acceleration = (0.0, 0.0, 0.0)
        else:
            dt = current_time - self._previous_time
            if dt < 0:
                raise ValueError("timestamp must not move backwards")
            if dt == 0:
                dt = 0.001
            angular_acceleration = tuple(
                (now - previous) / dt
                for now, previous in zip(angular_velocity, self._previous_gyro)
            )

        true_acceleration = compensate_acceleration(
            acceleration,
            angular_velocity,
            angular_acceleration,
            self.displacement,
        )

        self._previous_gyro = angular_velocity
        self._previous_time = current_time
        return IMUReading(
            timestamp=current_time,
            acceleration=acceleration,
            angular_velocity=angular_velocity,
            angular_acceleration=angular_acceleration,
            true_acceleration=true_acceleration,
            dt=dt,
        )


class LSM6DS3TRCReader:
    """Read an Adafruit LSM6DS3TR-C and compensate the lever arm."""

    def __init__(
        self,
        displacement: Sequence[float] = (0.05, 0.0, -0.02),
        i2c: Any | None = None,
        sensor: Any | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if sensor is None:
            if i2c is None:
                try:
                    import board

                    i2c = board.I2C()
                except (ImportError, RuntimeError, OSError) as exc:
                    raise RuntimeError(
                        "LSM6DS3TR-C hardware access requires board support "
                        "(install the 'imu' optional dependencies)"
                    ) from exc

            try:
                from adafruit_lsm6ds.lsm6ds3trc import LSM6DS3TRC
            except ImportError as exc:
                raise RuntimeError(
                    "LSM6DS3TR-C hardware access requires "
                    "adafruit-circuitpython-lsm6ds"
                ) from exc
            sensor = LSM6DS3TRC(i2c)

        self.sensor = sensor
        self.compensator = LeverArmCompensator(displacement, clock)

    def read(self) -> IMUReading:
        acceleration = _vector3(self.sensor.acceleration, "sensor acceleration")
        angular_velocity = _vector3(self.sensor.gyro, "sensor gyro")
        return self.compensator.update(acceleration, angular_velocity)

    def stream(self) -> Iterator[IMUReading]:
        while True:
            yield self.read()


def main() -> None:
    """Run the LSM6DS3TR-C compensated-reading demo."""

    reader = LSM6DS3TRCReader()
    print("LSM6DS3TR-C compensated acceleration")
    try:
        for reading in reader.stream():
            x, y, z = reading.true_acceleration
            gx, gy, gz = reading.angular_velocity
            print(
                f"True Accel -> X:{x:.2f}, Y:{y:.2f}, "
                f"Z:{z:.2f} m/s^2"
            )
            print(f"Raw Gyro   -> X:{gx:.2f}, Y:{gy:.2f}, Z:{gz:.2f} rad/s")
            print("")
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
