"""Verify the angular-rate plan with synthetic geometry, not measured accuracy.

From the repository root:
    python docs/measurements/2026-11-02-angular-rate/check_formulas.py

No production angular-rate feature, camera capture or actuator is invoked.
"""

import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np


def yaw(pixel, K, distortion):
    point = np.asarray(pixel, dtype=np.float64).reshape(1, 1, 2)
    normalized = cv2.undistortPoints(point, K, distortion)
    return math.atan2(float(normalized[0, 0, 0]), 1.0)


def yaw_jacobian(pixel, K, distortion, epsilon=0.5):
    pixel = np.asarray(pixel, dtype=np.float64)
    offsets = np.array([[epsilon, 0], [-epsilon, 0], [0, epsilon], [0, -epsilon]])
    normalized = cv2.undistortPoints((pixel + offsets).reshape(-1, 1, 2), K, distortion)
    angles = np.arctan2(normalized[:, 0, 0], 1.0)
    return np.array([(angles[0]-angles[1])/(2*epsilon), (angles[2]-angles[3])/(2*epsilon)])


def project_ray(x, y, K, distortion):
    ray = np.array([[x, y, 1.0]], dtype=np.float64)
    return cv2.projectPoints(ray, np.zeros(3), np.zeros(3), K, distortion)[0].reshape(2)


def main():
    K = np.array([[1000.0, 0, 1920], [0, 1050.0, 1080], [0, 0, 1]])
    zero = np.zeros(5)
    distortion = np.array([0.08, -0.025, 0.002, -0.003, 0.004])
    checks = []
    for name, offset, vx, expected in [
        ("pinhole_center", 0, 100, .1),
        ("pinhole_off_axis", 1000, 100, .05),
        ("signed_left_motion", 0, -100, -.1),
        ("vertical_only_pinhole", 300, 0, 0),
    ]:
        p = np.array([K[0,2]+offset, K[1,2]])
        estimate = float(yaw_jacobian(p, K, zero) @ np.array([vx, 40.]))
        error = abs(estimate-expected)
        assert error < 1e-7, (name, error)
        checks.append({"name": name, "expected_rad_s": expected, "estimated_rad_s": estimate, "absolute_error_rad_s": error})

    theta0, omega = .35, .12
    dt = 1e-5
    path = lambda t: project_ray(math.tan(theta0+omega*t), .2+.04*t, K, distortion)
    point = path(0)
    velocity = (path(dt)-path(-dt))/(2*dt)
    estimates = [float(yaw_jacobian(point, K, distortion, e) @ velocity) for e in [.25,.5,1.]]
    assert max(abs(v-omega) for v in estimates) < 1e-6
    checks.append({"name": "distorted_ray_known_yaw_rate", "expected_rad_s": omega,
                   "epsilon_pixels": [.25,.5,1.], "estimates_rad_s": estimates,
                   "max_absolute_error_rad_s": max(abs(v-omega) for v in estimates)})

    # Distortion can couple vertical pixel motion into the horizontal ray.
    vertical_path = lambda t: project_ray(.35, .2+.1*t, K, distortion)
    p = vertical_path(0); v = (vertical_path(dt)-vertical_path(-dt))/(2*dt)
    jac = yaw_jacobian(p, K, distortion)
    complete = float(jac @ v)
    assert abs(complete) < 1e-6
    checks.append({"name": "vertical_ray_motion_distortion_coupling", "expected_rad_s": 0.,
                   "estimated_rad_s": complete, "incorrect_vx_only_result_rad_s": float(jac[0]*v[0])})

    # Use the same continuous-coordinate crop/resize convention as geometry.py.
    sx, sy = .32, .3
    A = np.array([[sx,0,-400*sx],[0,sy,-200*sy],[0,0,1]])
    transformed_point = (A @ np.r_[point,1])[:2]
    transformed_velocity = velocity * [sx,sy]
    transformed_K = A @ K
    transformed = float(yaw_jacobian(transformed_point, transformed_K, distortion) @ transformed_velocity)
    assert abs(transformed-omega) < 1e-6
    checks.append({"name": "known_crop_and_anisotropic_resize", "expected_rad_s": omega,
                   "estimated_rad_s": transformed, "absolute_error_rad_s": abs(transformed-omega)})

    # A fixed ray can move in pixels while the zoom and principal point move.
    fx, fx_dot, cx_dot, x = 1200., 200., 10., .3
    offset, u_dot = fx*x, cx_dot+fx_dot*x
    corrected = (fx*(u_dot-cx_dot)-offset*fx_dot)/(fx**2+offset**2)
    incorrect = fx*u_dot/(fx**2+offset**2)
    assert corrected == 0.
    checks.append({"name": "zoom_and_principal_point_motion_fixed_ray", "expected_rad_s": 0.,
                   "compensated_rad_s": corrected, "incorrect_fixed_K_result_rad_s": incorrect})

    result = {"date": "2026-11-02", "status": "passed", "opencv_version": cv2.__version__,
              "numpy_version": np.__version__, "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "fixture": {"K":K.tolist(), "distortion":distortion.tolist(), "image_size":[3840,2160]},
              "scope": "Double-precision synthetic formula checks; no measured camera accuracy, runtime implementation, frame-rate or latency claim.",
              "checks": checks}
    target = Path(__file__).with_name("numerical_checks.json")
    target.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print(json.dumps(result,indent=2))


if __name__ == "__main__":
    main()
