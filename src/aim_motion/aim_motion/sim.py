"""Simple simulated robot for testing. No real physics."""

import math
from collections import deque

import numpy as np

from .controller import State, clip_length, wrap_angle


class SimRobot:
    # scale < 1: motors run slow. drift: sideways slide in m/s
    STEP = 0.001             # s
    WATCHDOG = 0.2           # s, stop if no command

    def __init__(self, x=0.0, y=0.0, theta=0.0, delay=0.03, max_accel=3.5, max_alpha=30.0,
                 scale=1.0, drift=0.0):
        self.pos, self.theta = np.array([x, y], float), theta
        self.vel, self.omega = np.zeros(2), 0.0
        self.delay, self.max_accel, self.max_alpha = delay, max_accel, max_alpha
        self.scale, self.drift = scale, drift
        self.t = 0.0
        self._queue = deque()
        self._cmd, self._cmd_time = (0.0, 0.0, 0.0), -math.inf

    def command(self, vx, vy, omega):
        self._queue.append((self.t + self.delay, (vx, vy, omega)))

    def advance(self, duration):
        for _ in range(round(duration / self.STEP)):
            self._tick(self.STEP)

    def _tick(self, h):
        while self._queue and self._queue[0][0] <= self.t:
            self._cmd_time, self._cmd = self._queue.popleft()
        vx, vy, w = self._cmd if self.t - self._cmd_time < self.WATCHDOG else (0.0, 0.0, 0.0)
        if (vx, vy, w) != (0.0, 0.0, 0.0):
            vx, vy = self.scale * vx, self.scale * vy + self.drift
        c, s = math.cos(self.theta), math.sin(self.theta)
        target = np.array([c * vx - s * vy, s * vx + c * vy])
        self.vel = self.vel + clip_length(target - self.vel, self.max_accel * h)
        self.omega += min(max(w - self.omega, -self.max_alpha * h), self.max_alpha * h)
        self.pos = self.pos + self.vel * h
        self.theta = wrap_angle(self.theta + self.omega * h)
        self.t += h

    def state(self):
        return State(*self.pos, self.theta, *self.vel, self.omega)
