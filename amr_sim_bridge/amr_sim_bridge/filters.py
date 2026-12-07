"""2차 Butterworth 저역 통과 (ROS 의존 없음). 원본: prev_sim imu_filter.py 의 Biquad (sha256 1a972364…), 그대로."""
import math


class Biquad:
    def __init__(self, fc, fs):
        k = math.tan(math.pi * fc / fs)
        q = 1.0 / math.sqrt(2.0)
        n = 1.0 / (1.0 + k / q + k * k)
        self.b0 = k * k * n
        self.b1 = 2.0 * self.b0
        self.b2 = self.b0
        self.a1 = 2.0 * (k * k - 1.0) * n
        self.a2 = (1.0 - k / q + k * k) * n
        self.z = None

    def __call__(self, x):
        if self.z is None:
            self.z = [x, x, x, x]       # x1, x2, y1, y2: start in steady state (no transient at boot)
        x1, x2, y1, y2 = self.z
        y = self.b0 * x + self.b1 * x1 + self.b2 * x2 - self.a1 * y1 - self.a2 * y2
        self.z = [x, x1, y, y1]
        return y
