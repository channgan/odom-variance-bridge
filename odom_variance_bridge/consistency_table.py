"""Absolute position-MSE calibration with 2–20 cm standard-deviation limits."""

import csv
from functools import lru_cache
import math
from pathlib import Path


MIN_VARIANCE_M2 = 0.0004
MAX_VARIANCE_M2 = 0.04


@lru_cache(maxsize=2)
def _knots(axis):
    path = Path(__file__).with_name('calibration') / f'consistency_{axis}_v1.csv'
    with path.open(encoding='utf-8', newline='') as stream:
        knots = tuple((float(row['residual_rms_mm']), float(row['variance_m2']))
                      for row in csv.DictReader(stream))
    if (len(knots) < 2 or knots[0] != (0., MIN_VARIANCE_M2)
            or knots[-1][1] != MAX_VARIANCE_M2
            or any(not math.isfinite(r) or not math.isfinite(v)
                   or r < 0 or not MIN_VARIANCE_M2 <= v <= MAX_VARIANCE_M2 for r,v in knots)
            or any(b[0] <= a[0] or b[1] < a[1] for a,b in zip(knots,knots[1:]))):
        raise ValueError(f'invalid {axis} absolute calibration')
    return knots


def _variance(residual_mm, axis):
    if not math.isfinite(residual_mm) or residual_mm < 0:
        raise ValueError('residual RMS must be finite and nonnegative')
    knots = _knots(axis)
    for (left, low), (right, high) in zip(knots, knots[1:]):
        if residual_mm <= right:
            weight = (residual_mm-left)/(right-left)
            return min(MAX_VARIANCE_M2, max(MIN_VARIANCE_M2, low+weight*(high-low)))
    return MAX_VARIANCE_M2


def position_variances_m2(horizontal_rms_mm, vertical_rms_mm):
    """Return XYZ position variances from 1 s RMS of 100 ms equivalent residuals.

    Horizontal RMS is sqrt((RMS_x**2 + RMS_y**2)/2). Variances are linearly
    interpolated between absolute MSE knots; the last measured slope extends
    to the exported 20 cm cap. The 0 mm / 2 cm endpoint is an engineering limit.
    """
    horizontal = _variance(horizontal_rms_mm, 'horizontal')
    vertical = _variance(vertical_rms_mm, 'vertical')
    return horizontal, horizontal, vertical


def variances_from_rms_cm(residual_rms_cm):
    """Adapter for the estimator's three per-axis raw RMS values."""
    values = tuple(residual_rms_cm)
    if len(values) != 3 or not all(math.isfinite(v) and v >= 0 for v in values):
        raise ValueError('expected three finite nonnegative residual RMS values')
    horizontal_mm = math.hypot(*values[:2]) / math.sqrt(2) * 10
    return position_variances_m2(horizontal_mm, values[2]*10)
