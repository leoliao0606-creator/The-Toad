from pathlib import Path

from setuptools import setup


ROOT = Path(__file__).resolve().parents[2]
IMU_PACKAGE = ROOT / "src" / "toad_imu"

setup(
    name="toad-imu",
    version="0.1.0",
    description="IMU lever-arm compensation and LSM6DS3TR-C reader",
    python_requires=">=3.6",
    packages=["toad_imu"],
    package_dir={"toad_imu": str(IMU_PACKAGE)},
    extras_require={"sensor": ["adafruit-circuitpython-lsm6ds==4.6.3"]},
)
