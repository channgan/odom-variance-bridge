"""Independent horizontal and vertical motion-capture calibration lookups."""

import csv
from functools import lru_cache
import math
from pathlib import Path


@lru_cache(maxsize=7)
def _knots(axis, version):
    versions = {"horizontal": ("v1", "v2", "v3", "v4", "v5"), "vertical": ("v1", "v2")}
    if axis not in versions or version not in versions[axis]:
        raise ValueError(f"unsupported {axis} table version: {version}")
    path = Path(__file__).with_name("calibration") / f"mocap_{axis}_{version}.csv"
    with path.open(encoding="utf-8", newline="") as table:
        return tuple(
            (float(row[f"{axis}_rms_mm"]), float(row["variance_multiplier"]))
            for row in csv.DictReader(table)
        )


def _multiplier(rms_mm, axis, version):
    if not math.isfinite(rms_mm) or rms_mm < 0:
        raise ValueError(f"{axis} residual RMS must be finite and nonnegative")
    knots = _knots(axis, version)
    if rms_mm <= knots[0][0]:
        return knots[0][1]
    for (left_mm, left_multiplier), (right_mm, right_multiplier) in zip(knots, knots[1:]):
        if rms_mm <= right_mm:
            weight = (rms_mm - left_mm) / (right_mm - left_mm)
            return left_multiplier + weight * (right_multiplier - left_multiplier)
    return knots[-1][1]


def horizontal_variance_multiplier(horizontal_rms_mm: float, *, version: str = "v5") -> float:
    """Return variance relative to (10 cm)^2 from horizontal residual RMS in mm.

    The floor is anchored at the assumed motion-capture reference residual:
    RMS <= 1.2 mm gives multiplier 0.01, hence a 1 cm output standard deviation.
    This assumed anchor is separate from the three measured LIO calibration bins.
    In v5, the final measured multiplier slope extends to multiplier 4 (20 cm
    standard deviation) before saturating. That extension is extrapolated.
    """
    return _multiplier(horizontal_rms_mm, "horizontal", version)


def vertical_variance_multiplier(vertical_rms_mm: float, *, version: str = "v2") -> float:
    """Return Z variance relative to (10 cm)^2 from 1 s vertical residual RMS.

    Input units are mm. RMS <= 0.2 mm gives multiplier 0.01, hence 1 cm standard
    deviation. Higher knots use vertical position MSE, with adjacent reversed
    bins pooled by frame count to give a nondecreasing calibration curve.
    In v2, the final measured multiplier slope extends to multiplier 4 (20 cm
    standard deviation) before saturating. That extension is extrapolated.
    """
    return _multiplier(vertical_rms_mm, "vertical", version)


def position_variances_m2(horizontal_rms_mm: float, vertical_rms_mm: float, *,
                          horizontal_version: str = "v5", vertical_version: str = "v2"):
    """Return (X, Y, Z) position marginal variances in m^2 from RMS values in mm.

    The horizontal input is sqrt((RMS_x^2 + RMS_y^2) / 2), not the 2-D norm.
    Each axis group uses its own lookup. Multipliers scale variance, not sigma.
    """
    horizontal = 0.01 * horizontal_variance_multiplier(horizontal_rms_mm, version=horizontal_version)
    vertical = 0.01 * vertical_variance_multiplier(vertical_rms_mm, version=vertical_version)
    return horizontal, horizontal, vertical
