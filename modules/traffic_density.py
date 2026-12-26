"""Module 3 - Traffic density analysis.

classify_density() is a pure function: it takes a vehicle count and an average
speed and returns LOW / MEDIUM / HIGH plus a human-readable reason. All
thresholds come from config.DENSITY_THRESHOLDS (or an explicit override), so
Phase 4 can reuse it per intersection.
"""

from dataclasses import dataclass

import config

LOW = "LOW"
MEDIUM = "MEDIUM"
HIGH = "HIGH"
_ORDER = {LOW: 0, MEDIUM: 1, HIGH: 2}


@dataclass(frozen=True)
class DensityResult:
    level: str
    count: int
    average_speed_kmh: float
    reason: str


def _level_from_count(count, t):
    if count >= t["high_count"]:
        return HIGH
    if count >= t["medium_count"]:
        return MEDIUM
    return LOW


def _level_from_speed(average_speed_kmh, t):
    if average_speed_kmh <= t["high_speed_kmh"]:
        return HIGH
    if average_speed_kmh <= t["medium_speed_kmh"]:
        return MEDIUM
    return LOW


def classify_density(count, average_speed_kmh, thresholds=None):
    """Classify traffic density from vehicle count and average speed (km/h)."""
    t = config.DENSITY_THRESHOLDS if thresholds is None else thresholds
    count_level = _level_from_count(count, t)

    if count >= t["min_vehicles_for_speed"]:
        speed_level = _level_from_speed(average_speed_kmh, t)
        level = max(count_level, speed_level, key=_ORDER.get)
        reason = (f"count={count} -> {count_level}; "
                  f"avg speed {average_speed_kmh:.1f} km/h -> {speed_level}")
    else:
        level = count_level
        reason = (f"count={count} -> {count_level}; speed ignored "
                  f"(fewer than {t['min_vehicles_for_speed']} vehicles)")

    return DensityResult(level=level, count=count,
                         average_speed_kmh=average_speed_kmh, reason=reason)