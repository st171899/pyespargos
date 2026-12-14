"""Order periodic delay bins after calibrated range zero without interpolation."""

import math
import numpy as np


def range_origin(zero):
    """Put the nearest calibrated LOS bin first in every range view."""
    if not math.isfinite(zero):
        return 0, float("nan")
    shift = math.floor(zero + 0.5)
    return shift, zero - shift


def range_indices(start, stop, zero, period):
    shift, _ = range_origin(zero)
    return (np.arange(start, stop) + shift) % period


def replay_shift(start_sample, period, zero=0.0):
    """Local index of a global replay phase in a complete receive period."""
    shift, _ = range_origin(zero)
    return (shift - start_sample) % period
