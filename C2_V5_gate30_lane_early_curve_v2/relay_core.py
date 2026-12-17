"""Validate source liveness while keeping the chosen ROS message intact."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Plan:
    received: float
    confidence: float
    valid: bool


def fresh(now, received, timeout):
    return received is not None and 0 <= now - received < timeout


class CommandInput:
    def __init__(self):
        self.message = None
        self.received = None
        self.last_stamp = None

    def update(self, now, message):
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp <= (0, 0) or self.last_stamp is not None and stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        drive = message.drive
        self.message = message if all(math.isfinite(value) for value in (
            drive.speed, drive.steering_angle, drive.acceleration, drive.jerk,
            drive.steering_angle_velocity)) else None
        self.received = now

    def get(self, now, timeout):
        return self.message if fresh(now, self.received, timeout) else None
