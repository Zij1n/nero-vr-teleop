"""Periodic deadlines that preserve cadence across late loop iterations."""
import math


class PeriodicDeadline:
    def __init__(self, rate_hz):
        if not math.isfinite(rate_hz) or rate_hz <= 0:
            raise ValueError('Rate must be finite and positive')
        self.period = 1 / rate_hz
        self.reset()

    def reset(self):
        self.deadline = None

    def ready(self, now):
        return self.deadline is None or now >= self.deadline

    def advance(self, now):
        if self.deadline is None:
            self.deadline = now + self.period
        elif now >= self.deadline:
            # Keep the original phase. Skip elapsed periods after a stall;
            # never queue a burst of old work or add each tick's lateness.
            periods = math.floor((now - self.deadline) / self.period) + 1
            self.deadline += periods * self.period
            if self.deadline <= now:  # Rounding at an exact period boundary.
                self.deadline += self.period
