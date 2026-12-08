"""Order periodic delay bins after calibrated range zero without interpolation."""

import math
import numpy as np


def range_origin(zero, include_zero=False):
    """Rotate to the nearest bin, or bracket zero for Doppler interpolation."""
    if not math.isfinite(zero):
        return 0, float("nan")
    shift = math.ceil(zero) - 1 if include_zero else math.floor(zero + 0.5)
    return shift, zero - shift


def range_indices(start, stop, zero, period, include_zero=False):
    shift, _ = range_origin(zero, include_zero)
    return (np.arange(start, stop) + shift) % period


def replay_shift(start_sample, period, zero=0.0):
    """Local index of a global replay phase in a complete receive period."""
    shift, _ = range_origin(zero)
    return (shift - start_sample) % period
