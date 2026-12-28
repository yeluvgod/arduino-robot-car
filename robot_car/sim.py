"""Small 2D simulation used by the tests and the --sim option.

It checks the logic, not real-world performance: no wheel slip, sensor noise
or serial delay.
"""
import math


class SimCar:
    WHEEL_BASE = 0.13      # m
    TOP_SPEED = 0.6        # m/s at full power (assumed)
    SENSOR_AHEAD = 0.08    # m
    SENSOR_GAP = 0.02      # m
    LINE_HALF_WIDTH = 0.015

    def __init__(self, path=lambda x: 0.0, y=0.0, heading=0.0, wall_x=None):
        self.path, self.wall_x = path, wall_x
        self.x, self.y, self.heading = 0.0, y, heading
        self.power = (0.0, 0.0)

    def drive(self, left, right):
        self.power = (left, right)

    def advance(self, dt):
        left, right = (p * self.TOP_SPEED for p in self.power)
        self.heading += (right - left) / self.WHEEL_BASE * dt
        speed = (left + right) / 2
        self.x += speed * math.cos(self.heading) * dt
        self.y += speed * math.sin(self.heading) * dt

    def _sensor(self, side):
        c, s = math.cos(self.heading), math.sin(self.heading)
        x = self.x + self.SENSOR_AHEAD * c - side * s
        y = self.y + self.SENSOR_AHEAD * s + side * c
        gap = abs(y - self.path(x))
        return max(0.0, 1.0 - max(0.0, gap - self.LINE_HALF_WIDTH) / 0.01)

    def read(self):
        distance = None
        if self.wall_x is not None and math.cos(self.heading) > 0.5:
            cm = (self.wall_x - self.x) / math.cos(self.heading) * 100
            distance = cm if cm < 200 else None
        return distance, tuple(self._sensor(s * self.SENSOR_GAP) for s in (1, 0, -1))

    def close(self):
        self.drive(0, 0)
