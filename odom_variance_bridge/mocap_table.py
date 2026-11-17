"""Lookup for the frozen horizontal motion-capture calibration."""

import csv
from functools import lru_cache
import math
from pathlib import Path


@lru_cache(maxsize=1)
def _knots():
    path = Path(__file__).with_name("calibration") / "mocap_horizontal_v1.csv"
    with path.open(encoding="utf-8", newline="") as table:
        return tuple(
            (float(row["horizontal_rms_mm"]), float(row["variance_multiplier"]))
            for row in csv.DictReader(table)
        )


def horizontal_variance_multiplier(horizontal_rms_mm: float) -> float:
    """Interpolate v1 by the 1 s horizontal radar-frame residual RMS in mm."""
    if not math.isfinite(horizontal_rms_mm) or horizontal_rms_mm < 0:
        raise ValueError("horizontal residual RMS must be finite and nonnegative")
    knots = _knots()
    if horizontal_rms_mm <= knots[0][0]:
        return knots[0][1]
    for (left_mm, left_multiplier), (right_mm, right_multiplier) in zip(knots, knots[1:]):
        if horizontal_rms_mm <= right_mm:
            weight = (horizontal_rms_mm - left_mm) / (right_mm - left_mm)
            return left_multiplier + weight * (right_multiplier - left_multiplier)
    return knots[-1][1]
