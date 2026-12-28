"""Bound the direction of new wheel displacement, never change a past pose."""
import math

MAX_BIAS = math.radians(2.5)
SLEW = math.radians(.8)  # radians per second


class TravelModel:
    def __init__(self):
        self.raw_x = self.raw_y = 0.
        self.used = 0.
        self.applied = self.target = self.expires = 0.

    def receive(self, angle, now, reset=False):
        if reset:
            self.target = self.applied = self.expires = 0.
            self.used = 0.
        elif type(angle) in (float, int) and math.isfinite(angle) and abs(angle) <= MAX_BIAS:
            self.target, self.expires = angle, now + .6
        else:
            self.target = self.expires = 0.

    def step(self, heading, speed, rate, dt, now, fresh):
        # Keep an independent uncorrected track for the next measurement.
        self.raw_x += math.cos(heading)*speed*dt
        self.raw_y += math.sin(heading)*speed*dt
        target = self.target if fresh and now <= self.expires else 0.
        change = max(0., min(.1, dt))*SLEW
        self.applied += min(change, max(-change, target-self.applied))
        # Calibration observations are straight and forward. Never apply a
        # lateral translation while pivoting or reversing.
        self.used = (self.applied*max(0., min(1., (.18-abs(rate))/.12))
                     if speed > 0 and fresh else 0.)
        return self.used
