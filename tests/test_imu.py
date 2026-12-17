from pytest import approx, raises

from toad_imu import (
    AccelerometerCalibration,
    LeverArmCompensator,
    MPU6050Reader,
    calibrate_six_side,
    compensate_acceleration,
)
from imu.imu_readings import compensate_acceleration as script_compensate


def test_imu_script_reexports_library_for_other_files():
    assert script_compensate((1.0, 2.0, 3.0), (0, 0, 0), (0, 0, 0)) == (
        1.0,
        2.0,
        3.0,
    )


def test_reader_wraps_mpu6050_sensor_values():
    class Sensor:
        acceleration = (1.0, 2.0, 9.81)
        gyro = (0.1, 0.2, 0.3)

    reader = MPU6050Reader(sensor=Sensor(), clock=lambda: 12.5)
    sample = reader.read()

    assert sample.timestamp == 12.5
    assert sample.acceleration == (1.0, 2.0, 9.81)
    assert sample.angular_velocity == (0.1, 0.2, 0.3)
    assert sample.true_acceleration == sample.acceleration


def test_six_side_calibration_finds_bias_and_scale_and_corrects_vectors():
    gravity = 9.80665
    bias = (0.2, -0.1, 0.3)
    scale = (1.1, 0.9, 1.05)
    samples = {}
    for axis, positive_face, negative_face in (
        (0, "+x", "-x"),
        (1, "+y", "-y"),
        (2, "+z", "-z"),
    ):
        positive = list(bias)
        negative = list(bias)
        positive[axis] += gravity / scale[axis]
        negative[axis] -= gravity / scale[axis]
        samples[positive_face] = [tuple(positive)] * 4
        samples[negative_face] = [tuple(negative)] * 4

    calibration = calibrate_six_side(samples)

    assert calibration.bias == approx(bias)
    assert calibration.scale == approx(scale)
    assert calibration.apply((bias[0] + 1.0 / scale[0], bias[1], bias[2])) == approx(
        (1.0, 0.0, 0.0)
    )
    assert AccelerometerCalibration.from_dict(calibration.to_dict()) == calibration


def test_six_side_calibration_rejects_missing_empty_and_reversed_faces():
    samples = {face: [(0.0, 0.0, 0.0)] for face in ("+x", "-x", "+y", "-y", "+z", "-z")}

    with raises(ValueError, match="exactly"):
        calibrate_six_side({face: values for face, values in samples.items() if face != "+x"})

    samples["+x"] = []
    with raises(ValueError, match="at least one"):
        calibrate_six_side(samples)

    samples["+x"] = [(-1.0, 0.0, 0.0)]
    samples["-x"] = [(1.0, 0.0, 0.0)]
    with raises(ValueError, match="read higher"):
        calibrate_six_side(samples)


def test_reader_applies_optional_accelerometer_calibration():
    class Sensor:
        acceleration = (1.0, 2.0, 3.0)
        gyro = (0.0, 0.0, 0.0)

    reader = MPU6050Reader(
        sensor=Sensor(),
        calibration=AccelerometerCalibration(
            bias=(1.0, 1.0, 1.0),
            scale=(2.0, 2.0, 2.0),
        ),
    )

    assert reader.read().acceleration == (0.0, 2.0, 4.0)


def install_fake_mpu6050(monkeypatch, chip_id):
    import sys
    from types import ModuleType

    class I2CDevice:
        def __init__(self, bus, address):
            self.bus = bus
            self.address = address

        def __enter__(self):
            return self

        def __exit__(self, exc_type, exc_value, traceback):
            return False

        def write_then_readinto(self, register, result):
            assert register == bytearray((0x75,))
            result[0] = chip_id

    class MPU6050:
        def __init__(self, bus, address=0x68):
            self.bus = bus
            self.address = address
            if self._device_id != 0x68:
                raise RuntimeError("Failed to find MPU6050 - check your wiring!")

        @property
        def _device_id(self):
            return self.bus.chip_id

    bus_device = ModuleType("adafruit_bus_device.i2c_device")
    bus_device.I2CDevice = I2CDevice
    package = ModuleType("adafruit_bus_device")
    package.__path__ = []
    package.i2c_device = bus_device
    mpu_module = ModuleType("adafruit_mpu6050")
    mpu_module.MPU6050 = MPU6050
    monkeypatch.setitem(sys.modules, "adafruit_bus_device", package)
    monkeypatch.setitem(sys.modules, "adafruit_bus_device.i2c_device", bus_device)
    monkeypatch.setitem(sys.modules, "adafruit_mpu6050", mpu_module)


def test_reader_constructs_adafruit_mpu6050_from_supplied_i2c(monkeypatch):
    class Bus:
        chip_id = 0x68

    install_fake_mpu6050(monkeypatch, 0x68)
    reader = MPU6050Reader(i2c=Bus())

    assert type(reader.sensor).__name__ == "MPU6050"


def test_reader_accepts_mpu6500_compatible_id_with_warning(monkeypatch):
    import pytest

    class Bus:
        chip_id = 0x70

    install_fake_mpu6050(monkeypatch, 0x70)
    with pytest.warns(RuntimeWarning, match="MPU-6500-compatible"):
        reader = MPU6050Reader(i2c=Bus())

    assert type(reader.sensor).__name__ == "MPU6500Compatible"


def test_reader_rejects_unknown_sensor_identity(monkeypatch):
    from pytest import raises

    class Bus:
        chip_id = 0x42

    install_fake_mpu6050(monkeypatch, 0x42)
    with raises(RuntimeError, match="Unsupported IMU chip ID 0x42"):
        MPU6050Reader(i2c=Bus())


def test_static_acceleration_remains_unchanged():
    assert compensate_acceleration(
        (1.0, 2.0, 3.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
    ) == (1.0, 2.0, 3.0)


def test_lever_arm_removes_tangential_and_centripetal_acceleration():
    # A radial point, angular velocity and acceleration around the Z axis.
    reading = compensate_acceleration(
        (2.0, 3.0, 4.0),
        (0.0, 0.0, 2.0),
        (0.0, 0.0, 1.0),
        (1.0, 0.0, 0.0),
    )
    assert reading == approx((6.0, 2.0, 4.0))


def test_stateful_compensator_tracks_angular_acceleration():
    times = iter((10.0, 10.1))
    compensator = LeverArmCompensator(displacement=(0.0, 0.0, 0.0), clock=lambda: next(times))

    first = compensator.update((1.0, 2.0, 3.0), (1.0, 2.0, 3.0))
    second = compensator.update((1.0, 2.0, 3.0), (2.0, 4.0, 6.0))

    assert first.angular_acceleration == (0.0, 0.0, 0.0)
    assert second.dt == approx(0.1)
    assert second.angular_acceleration == approx((10.0, 20.0, 30.0))


def test_compensator_rejects_backwards_or_invalid_timestamps():
    compensator = LeverArmCompensator(clock=lambda: 1.0)
    compensator.update((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), timestamp=1.0)

    with raises(ValueError, match="backwards"):
        compensator.update((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), timestamp=0.5)


def test_invalid_vectors_are_rejected():
    with raises(ValueError, match="three"):
        compensate_acceleration((1.0, 2.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    with raises(ValueError, match="finite"):
        compensate_acceleration((float("nan"), 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
