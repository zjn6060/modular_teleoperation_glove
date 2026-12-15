"""Translate native MuJoCo sidebar triggers into short LRA pulses."""

import math

from .model import FINGER_ORDER


class LraSidebar:
    def __init__(self, model, session, channels):
        self.session = session
        self.controls = {
            model.actuator(f"lra_{finger}_pulse").id: channel
            for finger, channel in zip(FINGER_ORDER, channels)
        }
        self.stop_control = model.actuator("lra_stop_all").id
        self.latched = set()

    def reset(self, data):
        self.session.stop()
        data.ctrl[list(self.controls)] = 0
        data.ctrl[self.stop_control] = 0
        self.latched.clear()

    def update(self, data):
        self.session.check()
        if data.ctrl[self.stop_control] >= 0.5:
            self.reset(data)
            return
        for actuator, channel in self.controls.items():
            value = float(data.ctrl[actuator])
            if not math.isfinite(value):
                self.reset(data)
                raise ValueError("LRA sidebar value must be finite.")
            if value <= 0.1:
                self.latched.discard(actuator)
            elif value >= 0.5 and actuator not in self.latched:
                self.session.trigger(channel)
                self.latched.add(actuator)
