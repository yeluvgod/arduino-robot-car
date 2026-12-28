"""Decision logic. No hardware here, so all of it can be tested on a laptop."""


def clamp(value, low=-1.0, high=1.0):
    return max(low, min(high, value))


def line_error(left, center, right, threshold=0.5):
    """Where the dark line is: -1 (left) to 1 (right). None if no sensor sees it."""
    if max(left, center, right) < threshold:
        return None
    return (right - left) / (left + center + right)


class LineFollower:
    """PD steering from three line sensors (0 = light floor, 1 = dark line)."""

    def __init__(self, speed=0.4, kp=0.5, kd=0.02):
        self.speed, self.kp, self.kd = speed, kp, kd
        self.last_error = 0.0

    def step(self, sensors, dt):
        error = line_error(*sensors)
        if error is None:
            # Line lost: keep turning toward the side it was last seen on.
            error = clamp(self.last_error * 2)
        turn = self.kp * error + self.kd * (error - self.last_error) / dt
        self.last_error = error
        # Line on the right means a positive error, so the left wheel speeds up.
        return clamp(self.speed + turn), clamp(self.speed - turn)


class ObstacleAvoider:
    """Drive forward; when something is close, back up, then turn right."""

    def __init__(self, speed=0.5, stop_cm=20, back_s=0.6, turn_s=0.7):
        self.speed, self.stop_cm = speed, stop_cm
        self.back_s, self.turn_s = back_s, turn_s
        self.state, self.time_left = "forward", 0.0

    def step(self, distance_cm, dt):
        """distance_cm is None when nothing is in range."""
        if self.state == "forward":
            if distance_cm is not None and distance_cm < self.stop_cm:
                self.state, self.time_left = "back", self.back_s
        else:
            self.time_left -= dt
            if self.time_left <= 0:
                if self.state == "back":
                    self.state, self.time_left = "turn", self.turn_s
                else:
                    self.state = "forward"
        s = self.speed
        return {"forward": (s, s), "back": (-s, -s), "turn": (s, -s)}[self.state]
