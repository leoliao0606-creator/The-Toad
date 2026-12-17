"""IMU demo entry point and import-compatible access to the toad_imu library."""

from toad_imu import (
    AccelerometerCalibration,
    IMUReading,
    LeverArmCompensator,
    MPU6050Reader,
    calibrate_six_side,
    compensate_acceleration,
)
from toad_imu.imu import main

__all__ = [
    "AccelerometerCalibration",
    "IMUReading",
    "LeverArmCompensator",
    "MPU6050Reader",
    "calibrate_six_side",
    "compensate_acceleration",
]


if __name__ == "__main__":
    main()
