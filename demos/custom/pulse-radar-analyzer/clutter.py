"""Short-lived, complex-IQ background estimates for moving-target displays."""

from collections import deque

import numpy as np


def replay_sections(start, length, period, width, limit=None):
    """Group rows at the same replay phase without copying IQ samples."""
    sections = period // width
    for row in range(min(length // width, sections)):
        phase = (start + row * width) % period
        if limit is None or phase < limit:
            yield phase, slice(row, None, sections)


class RollingClutter:
    # At 25 acquisitions/s the time bound retains about ten snapshots. The
    # count bound also limits adaptation at high rates. Departed targets leave
    # the estimate after at most 16 new chunks or 0.4 s of ongoing reception.
    def __init__(self, chunks=16, max_age=0.4):
        self.chunks, self.max_age = chunks, max_age
        self.clear()

    def clear(self):
        self.history = {}
        self.sums = {}
        self.last_index = {}

    def process(self, index, traces, now, *, phase=0):
        """Subtract previous raw acquisitions, then learn this acquisition.

        Work before display decimation and matched filtering. Learning only
        rendered frames would make ghost duration depend on GUI load. Never
        train on residuals or add the current target to its own background.
        """
        cleaned = {}
        for antenna, values in traces.items():
            key = (phase, antenna)
            trace = np.asarray(values, dtype=np.complex64)
            snapshot = trace.mean(axis=0) if trace.ndim == 2 and len(trace) > 1 else trace.reshape(-1)
            history = self.history.setdefault(key, deque())
            if key not in self.sums or self.sums[key].shape != snapshot.shape:
                history.clear()
                self.sums[key] = np.zeros(snapshot.shape, np.complex128)
                self.last_index.pop(key, None)
            total = self.sums[key]
            while history and (len(history) > self.chunks or now - history[0][0] >= self.max_age):
                total -= history.popleft()[1]
            # The first acquisition establishes the background; do not flash
            # the entire static scene while the rolling estimate warms up.
            background = total / len(history) if history else snapshot
            cleaned[antenna] = (trace - background).astype(np.complex64, copy=False)
            if index > self.last_index.get(key, index - 1):
                history.append((now, snapshot.copy()))
                total += snapshot
                self.last_index[key] = index
                while len(history) > self.chunks:
                    total -= history.popleft()[1]
        return cleaned
