"""MCU-to-host clock offset estimation (no ROS imports)."""

from __future__ import annotations

from collections import deque


class ClockSync:
    """Offset = host_receive_time - mcu_time, minimum over a sliding window.

    The minimum is the sample with the least transport delay, so it is the best
    estimate of the true offset.
    """

    def __init__(self, window_s: float = 10.0) -> None:
        self._window_s = window_s
        self._samples: deque[tuple[float, float]] = deque()  # (host_s, offset_s)

    @property
    def valid(self) -> bool:
        return bool(self._samples)

    @property
    def offset(self) -> float:
        """Current offset in seconds (0.0 before the first sample)."""
        return min(o for _, o in self._samples) if self._samples else 0.0

    def update(self, mcu_us: int, host_s: float) -> None:
        """Add a sample: a packet stamped `mcu_us` was received at `host_s`."""
        self._samples.append((host_s, host_s - mcu_us * 1e-6))
        while self._samples and host_s - self._samples[0][0] > self._window_s:
            self._samples.popleft()

    def to_host(self, mcu_us: int) -> float:
        """Convert an MCU timestamp to host time in seconds."""
        return mcu_us * 1e-6 + self.offset
