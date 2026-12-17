from pathlib import Path

from setuptools import setup


ROOT = Path(__file__).resolve().parents[2]
IMU_PACKAGE = ROOT / "src" / "toad_imu"

setup(
    name="toad-imu",
    version="0.1.2",
    description="IMU lever-arm compensation and MPU-6050/MPU-6500 reader",
    python_requires=">=3.6",
    packages=["toad_imu"],
    package_dir={"toad_imu": str(IMU_PACKAGE)},
    extras_require={"sensor": ["adafruit-circuitpython-mpu6050==1.3.10"]},
)
