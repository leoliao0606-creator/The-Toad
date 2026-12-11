# # SPDX-FileCopyrightText: Copyright (c) 2020 Bryan Siepert for Adafruit Industries
# # SPDX-License-Identifier: MIT
# import math
# import time

# import board
# import busio
# import digitalio

# from adafruit_lsm6ds.lsm6ds3trc import LSM6DS3TRC

# # Enable power for the IMU on the Seeed XIAO nRF52840 Sense
# # imupwr = digitalio.DigitalInOut(board.IMU_PWR)
# # imupwr.direction = digitalio.Direction.OUTPUT
# # imupwr.value = True
# # time.sleep(0.1)

# # imu_i2c = busio.I2C(board.IMU_SCL, board.IMU_SDA)
# # sensor = LSM6DS3TRC(imu_i2c)

# i2c = board.I2C()  # Uses Jetson Nano default SCL/SDA (I2C bus 1)
# sensor = LSM6DS3TRC(i2c)

# # Define the physical displacement (lever arm) from the center of rotation in meters (X, Y, Z)
# # Update these values based on your physical hardware setup.
# DISPLACEMENT = (0.05, 0.0, -0.02)  # e.g., 5 cm on X, 0 on Y, -2 cm on Z

# # Variables for storing previous gyro state to calculate angular acceleration (alpha)
# prev_gyro_x, prev_gyro_y, prev_gyro_z = sensor.gyro
# prev_time = time.monotonic()

# while True:
#   current_time = time.monotonic()
#   dt = current_time - prev_time
#   if dt <= 0:
#     dt = 0.001  # Prevent division by zero

#   # Read raw sensor data
#   accel_x, accel_y, accel_z = sensor.acceleration
#   gyro_x, gyro_y, gyro_z = sensor.gyro

#   # 1. Estimate angular acceleration (alpha = d_omega / dt)
#   alpha_x = (gyro_x - prev_gyro_x) / dt
#   alpha_y = (gyro_y - prev_gyro_y) / dt
#   alpha_z = (gyro_z - prev_gyro_z) / dt

#   # Update previous gyro and time values
#   prev_gyro_x, prev_gyro_y, prev_gyro_z = gyro_x, gyro_y, gyro_z
#   prev_time = current_time

#   rx, ry, rz = DISPLACEMENT

#   # 2. Compute Tangential Acceleration component: alpha x r
#   # (alpha_y * rz - alpha_z * ry, alpha_z * rx - alpha_x * rz, alpha_x * ry - alpha_y * rx)
#   tangential_x = (alpha_y * rz) - (alpha_z * ry)
#   tangential_y = (alpha_z * rx) - (alpha_x * rz)
#   tangential_z = (alpha_x * ry) - (alpha_y * rx)

#   # 3. Compute Centripetal Acceleration component: omega x (omega x r)
#   # First cross product: omega x r = (omega_y*rz - omega_z*ry, omega_z*rx - omega_x*rz, omega_x*ry - omega_y*rx)
#   omega_cross_r_x = (gyro_y * rz) - (gyro_z * ry)
#   omega_cross_r_y = (gyro_z * rx) - (gyro_x * rz)
#   omega_cross_r_z = (gyro_x * ry) - (gyro_y * rx)

#   # Second cross product: omega x (omega x r)
#   centripetal_x = (gyro_y * omega_cross_r_z) - (gyro_z * omega_cross_r_y)
#   centripetal_y = (gyro_z * omega_cross_r_x) - (gyro_x * omega_cross_r_z)
#   centripetal_z = (gyro_x * omega_cross_r_y) - (gyro_y * omega_cross_r_x)

#   # 4. Subtract rotational artifacts from measured acceleration to get true linear acceleration
#   true_accel_x = accel_x - (tangential_x + centripetal_x)
#   true_accel_y = accel_y - (tangential_y + centripetal_y)
#   true_accel_z = accel_z - (tangential_z + centripetal_z)

#   # Print output
#   print(f"True Accel -> X:{true_accel_x:.2f}, Y:{true_accel_y:.2f}, Z:{true_accel_z:.2f} m/s^2")
#   print(f"Raw Gyro   -> X:{gyro_x:.2f}, Y:{gyro_y:.2f}, Z:{gyro_z:.2f} rad/s")
#   print("")

#   time.sleep(0.05)  # Shorter loop delay for better derivative accuracy

"""IMU demo entry point and import-compatible access to the toad_imu library."""

from toad_imu import (
    IMUReading,
    LeverArmCompensator,
    LSM6DS3TRCReader,
    compensate_acceleration,
)
from toad_imu.imu import main

__all__ = [
    "IMUReading",
    "LeverArmCompensator",
    "LSM6DS3TRCReader",
    "compensate_acceleration",
]


if __name__ == "__main__":
    main()