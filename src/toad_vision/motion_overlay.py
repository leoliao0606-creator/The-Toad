"""Advisory image-motion rendering, separate from detections and control."""

import math

import cv2
import numpy as np


def _pair(value):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        return None
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value):
        return None
    return value


def draw_motion(image, motion, *, scale_x=1., scale_y=1.):
    """Draw source-coordinate motion onto an annotated image in place.

    Dashed ellipses show twice the model position standard deviation; these are
    not calibrated coverage probabilities. Arrows indicate direction, with a
    capped display length; numeric speed always retains source-image px/s.
    """
    if not isinstance(motion, dict) or motion.get("status") not in {"observed", "predicted"}:
        return
    center = _pair(motion.get("center_px"))
    velocity = _pair(motion.get("velocity_px_s"))
    if center is None or velocity is None:
        return
    height, width = image.shape[:2]
    x, y = center[0] * scale_x, center[1] * scale_y
    if not 0 <= x < width or not 0 <= y < height:
        return
    predicted = motion["status"] == "predicted"
    color = (255, 186, 120) if predicted else (80, 230, 170)
    point = (round(x), round(y))
    if predicted:
        spread = _pair(motion.get("spread_px"))
        if spread is not None and min(spread) >= 0:
            axes = (min(width, max(6, round(2 * spread[0] * scale_x))),
                    min(height, max(6, round(2 * spread[1] * scale_y))))
            for start in range(0, 360, 30):
                cv2.ellipse(image, point, axes, 0, start, start + 16, color, 1, cv2.LINE_AA)
        cv2.drawMarker(image, point, color, cv2.MARKER_TILTED_CROSS, 12, 2, cv2.LINE_AA)
        age = motion.get("age_ms")
        label = f"PREDICTED {age:.0f} ms - not detected" if isinstance(age, (int, float)) and math.isfinite(age) else "PREDICTED - not detected"
        text_width = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .42, 1)[0][0]
        origin = (max(0, min(point[0] + 8, width - text_width - 2)), max(14, min(height - 4, point[1] - 12)))
        cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, .42, color, 1, cv2.LINE_AA)
    vector = np.array([velocity[0] * scale_x, velocity[1] * scale_y], dtype=float) * .15
    length = float(np.hypot(*vector))
    if length >= 1:
        vector *= min(1., min(120., width * .2) / length)
        end = (round(x + vector[0]), round(y + vector[1]))
        cv2.arrowedLine(image, point, end, color, 2, cv2.LINE_AA, tipLength=.25)
    speed = motion.get("speed_px_s")
    if not predicted and isinstance(speed, (int, float)) and math.isfinite(speed):
        cv2.putText(image, f"{speed:.0f} px/s", (max(0, min(point[0] + 8, width - 95)),
                    max(14, min(height - 4, point[1] + 18))), cv2.FONT_HERSHEY_SIMPLEX, .42, color, 1, cv2.LINE_AA)
