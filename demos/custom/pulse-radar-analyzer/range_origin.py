"""Order periodic delay bins after calibrated range zero without interpolation."""
import math
import numpy as np


def range_origin(zero, include_zero=False):
    """Rotate at zero; optionally retain the immediately preceding sample."""
    if not math.isfinite(zero):
        return 0, float('nan')
    shift = math.ceil(zero) - int(include_zero)
    return shift, zero - shift


def range_indices(start, stop, zero, period, include_zero=False):
    shift, _ = range_origin(zero, include_zero)
    return (np.arange(start, stop) + shift) % period
