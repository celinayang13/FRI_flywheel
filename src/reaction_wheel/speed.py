from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from math import pi

SECONDS_PER_MINUTE = 60.0
DEGREES_PER_REVOLUTION = 360.0
RADIANS_PER_REVOLUTION = 2.0 * pi
RPM_PER_RADIAN_PER_SECOND = SECONDS_PER_MINUTE / RADIANS_PER_REVOLUTION
DEGREES_PER_RADIAN = DEGREES_PER_REVOLUTION / RADIANS_PER_REVOLUTION


def rpm_from_counts(
    previous_count: int,
    current_count: int,
    dt: float,
    counts_per_rev: int,
) -> float:
    if dt <= 0 or counts_per_rev <= 0:
        return 0.0
    delta_counts = current_count - previous_count
    return (delta_counts * SECONDS_PER_MINUTE) / (counts_per_rev * dt)


def radians_per_second_to_rpm(value: float) -> float:
    return value * RPM_PER_RADIAN_PER_SECOND


def radians_per_second_to_degrees_per_second(value: float) -> float:
    return value * DEGREES_PER_RADIAN


@dataclass
class RollingRpmEstimator:
    counts_per_rev: int
    window_seconds: float
    _samples: deque[tuple[float, int]] = field(default_factory=deque, init=False)

    def reset(self, timestamp: float, count: int) -> None:
        self._samples.clear()
        self._samples.append((timestamp, count))

    def update(self, timestamp: float, count: int) -> float:
        self._samples.append((timestamp, count))

        cutoff = timestamp - max(self.window_seconds, 0.0)
        while len(self._samples) > 2 and self._samples[1][0] <= cutoff:
            self._samples.popleft()

        if len(self._samples) < 2:
            return 0.0

        oldest_time, oldest_count = self._samples[0]
        return rpm_from_counts(
            previous_count=oldest_count,
            current_count=count,
            dt=timestamp - oldest_time,
            counts_per_rev=self.counts_per_rev,
        )
