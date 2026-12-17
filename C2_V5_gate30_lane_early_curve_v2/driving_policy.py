"""Joystick deadman interlock, independent of ROS."""
from dataclasses import dataclass
import math
from pathlib import Path

import yaml


@dataclass(frozen=True)
class DrivingSettings:
    joy_timeout: float
    manual_button: int
    autonomous_button: int

    def __post_init__(self):
        if (type(self.joy_timeout) not in (int, float) or not math.isfinite(self.joy_timeout)
                or not 0 < self.joy_timeout <= 0.20):
            raise ValueError('Joystick timeout must be greater than zero and at most 0.20 seconds')
        if (type(self.manual_button) is not int or type(self.autonomous_button) is not int
                or (self.manual_button, self.autonomous_button) != (4, 5)):
            raise ValueError('Jetson joystick profile requires manual button 4 and autonomous button 5')


def read_driving_settings(path):
    return DrivingSettings(**yaml.safe_load(Path(path).read_text(encoding='utf-8')))


class Deadman:
    def __init__(self, settings):
        self.settings = settings
        self.received = None
        self.autonomous_pressed = False
        self.released_since_loss = False

    def update(self, now, buttons):
        timeout = self.settings.joy_timeout
        if self.received is None or not 0 <= now - self.received < timeout:
            self.released_since_loss = False
        if len(buttons) <= self.settings.autonomous_button:
            self.received = None
            self.autonomous_pressed = False
            self.released_since_loss = False
            return
        self.received = now
        manual = bool(buttons[self.settings.manual_button])
        autonomous = bool(buttons[self.settings.autonomous_button])
        if not autonomous:
            self.released_since_loss = True
        self.autonomous_pressed = autonomous and not manual

    def allowed(self, now):
        fresh = (self.received is not None
                 and 0 <= now - self.received < self.settings.joy_timeout)
        if not fresh:
            self.released_since_loss = False
        return fresh and self.released_since_loss and self.autonomous_pressed

