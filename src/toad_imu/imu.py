"""MPU-6050 readings and lever-arm acceleration compensation."""

import math
import time
import warnings
from typing import (
    Any,
    Callable,
    Dict,
    Iterator,
    List,
    Mapping,
    NamedTuple,
    Optional,
    Sequence,
    Tuple,
)


class IMUReading(NamedTuple):
    """A timestamped measured and compensated IMU sample."""

    timestamp: float
    acceleration: Tuple[float, float, float]
    angular_velocity: Tuple[float, float, float]
    angular_acceleration: Tuple[float, float, float]
    true_acceleration: Tuple[float, float, float]
    dt: float


class AccelerometerCalibration(NamedTuple):
    """Per-axis accelerometer bias and scale correction."""

    bias: Tuple[float, float, float]
    scale: Tuple[float, float, float]

    def apply(self, acceleration: Sequence[float]) -> Tuple[float, float, float]:
        """Correct an acceleration vector using this calibration.

        Inputs:
            acceleration (Sequence[float]): Measured acceleration in m/s^2.
        Outputs:
            tuple[float, float, float]: Bias- and scale-corrected acceleration
                in m/s^2.
        """
        values = _vector3(acceleration, "acceleration")
        bias = _vector3(self.bias, "calibration bias")
        scale = _vector3(self.scale, "calibration scale")
        if any(value <= 0 for value in scale):
            raise ValueError("calibration scale values must be positive")
        return tuple(
            (value - offset) * factor
            for value, offset, factor in zip(values, bias, scale)
        )

    def to_dict(self) -> Dict[str, List[float]]:
        """Convert the calibration to a JSON-serializable dictionary.

        Inputs:
            None.
        Outputs:
            dict[str, list[float]]: Calibration bias and scale vectors.
        """
        return {"bias": list(self.bias), "scale": list(self.scale)}

    @classmethod
    def from_dict(
        cls, values: Mapping[str, Sequence[float]]
    ) -> "AccelerometerCalibration":
        """Create a calibration from its serialized dictionary form.

        Inputs:
            values (Mapping[str, Sequence[float]]): Dictionary containing
                three-value ``bias`` and ``scale`` vectors.
        Outputs:
            AccelerometerCalibration: Validated calibration object.
        """
        if set(values) != {"bias", "scale"}:
            raise ValueError("calibration data must contain only bias and scale")
        bias = _vector3(values["bias"], "calibration bias")
        scale = _vector3(values["scale"], "calibration scale")
        if any(value <= 0 for value in scale):
            raise ValueError("calibration scale values must be positive")
        return cls(bias, scale)


def _vector3(values: Sequence[float], name: str) -> Tuple[float, float, float]:
    """Validate a three-component vector and convert its values to floats.

    Inputs:
        values (Sequence[float]): The vector to validate and convert.
        name (str): The vector name used in validation error messages.
    Outputs:
        tuple[float, float, float]: The validated vector as three floats.
    """
    if len(values) != 3:
        raise ValueError(f"{name} must contain exactly three values")
    result = tuple(float(value) for value in values)
    if not all(value == value and abs(value) != float("inf") for value in result):
        raise ValueError(f"{name} must contain only finite numbers")
    return result


def calibrate_six_side(
    samples_by_face: Mapping[str, Sequence[Sequence[float]]],
    gravity: float = 9.80665,
) -> AccelerometerCalibration:
    """Calculate per-axis accelerometer bias and scale from six static poses.

    Each sample group must contain repeated acceleration vectors collected
    while one named sensor axis points upward (``+x``, ``-x``, ``+y``, ``-y``,
    ``+z``, or ``-z``). This corrects per-axis bias and scale; it does not
    correct cross-axis misalignment.

    Inputs:
        samples_by_face (Mapping[str, Sequence[Sequence[float]]]): Non-empty
            groups of measured acceleration vectors for all six orientations.
        gravity (float): Local gravity magnitude in m/s^2; defaults to
            standard gravity, 9.80665.
    Outputs:
        AccelerometerCalibration: Per-axis bias and scale correction.
    """
    expected_faces = {"+x", "-x", "+y", "-y", "+z", "-z"}
    if set(samples_by_face) != expected_faces:
        raise ValueError(
            "samples_by_face must contain exactly +x, -x, +y, -y, +z, and -z"
        )

    gravity = float(gravity)
    if not gravity == gravity or abs(gravity) == float("inf") or gravity <= 0:
        raise ValueError("gravity must be a finite positive number")

    means = {}
    for face in expected_faces:
        samples = samples_by_face[face]
        if len(samples) == 0:
            raise ValueError("each orientation must contain at least one sample")
        vectors = [_vector3(sample, "{} samples".format(face)) for sample in samples]
        means[face] = tuple(
            math.fsum(vector[axis] for vector in vectors) / len(vectors)
            for axis in range(3)
        )

    biases = []
    scales = []
    for axis, positive_face, negative_face in (
        (0, "+x", "-x"),
        (1, "+y", "-y"),
        (2, "+z", "-z"),
    ):
        positive = means[positive_face][axis]
        negative = means[negative_face][axis]
        span = positive - negative
        if span <= 0:
            raise ValueError(
                "{} samples must read higher than {} samples on that axis".format(
                    positive_face, negative_face
                )
            )
        biases.append((positive + negative) / 2.0)
        scales.append((2.0 * gravity) / span)

    return AccelerometerCalibration(tuple(biases), tuple(scales))


def compensate_acceleration(
    acceleration: Sequence[float],
    angular_velocity: Sequence[float],
    angular_acceleration: Sequence[float],
    displacement: Sequence[float] = (0.00, 0.00, 0.00),
) -> Tuple[float, float, float]:
    """Remove rotational acceleration caused by a sensor's lever arm.

    Inputs:
        acceleration (Sequence[float]): Measured acceleration in m/s^2.
        angular_velocity (Sequence[float]): Angular velocity in rad/s.
        angular_acceleration (Sequence[float]): Angular acceleration in rad/s^2.
        displacement (Sequence[float]): Sensor offset from the rotation center
            in meters; defaults to (0.00, 0.00, 0.00).
    Outputs:
        tuple[float, float, float]: Linear acceleration with tangential and
            centripetal components removed, in m/s^2.
    """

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
        displacement: Sequence[float] = (0.00, 0.00, 0.00),
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        """Create a stateful lever-arm compensator.

        Inputs:
            displacement (Sequence[float]): Sensor offset from the rotation
                center in meters; defaults to (0.00, 0.00, 0.00).
            clock (Callable[[], float]): Function returning the current
                timestamp in seconds; defaults to time.monotonic.
        Outputs:
            None: Initializes the compensator state.
        """
        self.displacement = _vector3(displacement, "displacement")
        self.clock = clock
        self._previous_gyro: Optional[Tuple[float, float, float]] = None
        self._previous_time: Optional[float] = None

    def reset(self) -> None:
        """Clear the previous sample used to estimate angular acceleration.

        Inputs:
            None.
        Outputs:
            None: Clears the saved gyro vector and timestamp.
        """
        self._previous_gyro = None
        self._previous_time = None

    def update(
        self,
        acceleration: Sequence[float],
        angular_velocity: Sequence[float],
        timestamp: Optional[float] = None,
    ) -> IMUReading:
        """Process one timestamped acceleration and angular-velocity sample.

        Inputs:
            acceleration (Sequence[float]): Measured acceleration in m/s^2.
            angular_velocity (Sequence[float]): Measured angular velocity in
                rad/s.
            timestamp (float | None): Sample timestamp in seconds. If omitted,
                the configured clock is used.
        Outputs:
            IMUReading: Timestamp, input vectors, estimated angular
                acceleration, compensated acceleration, and sample interval.
        """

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


class MPU6050Reader:
    """Read an MPU-6050 or compatible MPU-6500 and compensate the lever arm."""

    def __init__(
        self,
        displacement: Sequence[float] = (0.00, 0.00, 0.00),
        i2c: Optional[Any] = None,
        sensor: Optional[Any] = None,
        clock: Callable[[], float] = time.monotonic,
        address: int = 0x68,
        calibration: Optional[AccelerometerCalibration] = None,
    ) -> None:
        """Create a reader for an MPU-6050 or compatible MPU-6500 sensor.

        Inputs:
            displacement (Sequence[float]): Sensor offset from the rotation
                center in meters; defaults to (0.00, 0.00, 0.00).
            i2c (Any | None): Existing I2C bus; when omitted, board.I2C() is
                used if no sensor instance is supplied.
            sensor (Any | None): Existing sensor-compatible object exposing
                acceleration and gyro vectors; if omitted, a sensor is
                constructed using i2c.
            clock (Callable[[], float]): Function returning the current
                timestamp in seconds; defaults to time.monotonic.
            address (int): Seven-bit I2C device address; defaults to 0x68.
            calibration (AccelerometerCalibration | None): Optional
                six-side accelerometer calibration applied to each sample.
        Outputs:
            None: Initializes the sensor reader and compensator. A chip ID of
                0x70 selects the MPU-6500-compatible path with a warning.
        """
        if sensor is None:
            if i2c is None:
                try:
                    import board

                    i2c = board.I2C()
                except (ImportError, RuntimeError, OSError) as exc:
                    raise RuntimeError(
                        "MPU-6050 hardware access requires board support "
                        "(install the 'imu' optional dependencies)"
                    ) from exc

            try:
                from adafruit_bus_device.i2c_device import I2CDevice
                from adafruit_mpu6050 import MPU6050
            except ImportError as exc:
                raise RuntimeError(
                    "MPU hardware access requires adafruit-circuitpython-mpu6050 "
                    "and adafruit-circuitpython-busdevice"
                ) from exc

            who_am_i = bytearray(1)
            with I2CDevice(i2c, address) as device:
                device.write_then_readinto(bytearray((0x75,)), who_am_i)

            if who_am_i[0] == 0x68:
                sensor = MPU6050(i2c, address=address)
            elif who_am_i[0] == 0x70:
                warnings.warn(
                    "WHO_AM_I is 0x70; using the MPU-6500-compatible "
                    "register layout. Verify readings against the sensor.",
                    RuntimeWarning,
                    stacklevel=2,
                )

                class MPU6500Compatible(MPU6050):
                    @property
                    def _device_id(self) -> int:
                        return 0x68

                sensor = MPU6500Compatible(i2c, address=address)
            else:
                raise RuntimeError(
                    "Unsupported IMU chip ID 0x{:02X} at I2C address "
                    "0x{:02X}; expected 0x68 (MPU-6050) or 0x70 "
                    "(MPU-6500-compatible)".format(who_am_i[0], address)
                )

        self.sensor = sensor
        self.calibration = calibration
        self.compensator = LeverArmCompensator(displacement, clock)

    def read(self) -> IMUReading:
        """Read and compensate one sample from the connected sensor.

        Inputs:
            None.
        Outputs:
            IMUReading: Timestamped sensor readings. Acceleration is
                calibration-corrected when a calibration was provided.
        """
        acceleration = _vector3(self.sensor.acceleration, "sensor acceleration")
        if self.calibration is not None:
            acceleration = self.calibration.apply(acceleration)
        angular_velocity = _vector3(self.sensor.gyro, "sensor gyro")
        return self.compensator.update(acceleration, angular_velocity)

    def stream(self) -> Iterator[IMUReading]:
        """Yield compensated readings continuously from the connected sensor.

        Inputs:
            None.
        Outputs:
            Iterator[IMUReading]: An endless iterator of timestamped samples.
        """
        while True:
            yield self.read()


def main() -> None:
    """Run the MPU-6050 compensated-reading demo.

    Inputs:
        None.
    Outputs:
        None: Prints compensated acceleration and raw angular velocity until
            interrupted.
    """

    reader = MPU6050Reader()
    print("MPU-6050 compensated acceleration")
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
