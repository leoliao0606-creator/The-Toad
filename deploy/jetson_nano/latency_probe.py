"""Bounded optical samples sharing the live capture clock; enabled explicitly."""
import base64
from collections import deque
from copy import deepcopy
import threading
import time
import cv2


class CaptureProbe:
    def __init__(self, capacity=1800):
        self.lock = threading.Lock()
        self.samples = deque(maxlen=capacity)
        self.results = deque(maxlen=600)

    def capture(self, sequence, arrived, frame):
        # Resize before grayscale conversion to keep optional probe cost small.
        gray = cv2.cvtColor(cv2.resize(frame,(80,45),interpolation=cv2.INTER_NEAREST),cv2.COLOR_BGR2GRAY)
        sample = {'sequence':sequence, 'capture_monotonic_s':arrived,
                  'gray_base64':base64.b64encode(gray.tobytes()).decode('ascii')}
        with self.lock:
            self.samples.append(sample)

    def result(self, row):
        with self.lock:
            self.results.append({'sequence':row['sequence'],
                'capture_monotonic_s':row['capture_monotonic_s'],
                'processing_completed_monotonic_s':row['processing_completed_monotonic_s'],
                'preview_completed_monotonic_s':row['preview_completed_monotonic_s']})

    def snapshot(self):
        with self.lock:
            return {'server_monotonic_s':time.monotonic(), 'gray_size':[80,45],
                    'capture_samples':list(self.samples), 'result_samples':deepcopy(list(self.results))}
