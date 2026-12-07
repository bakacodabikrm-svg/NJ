"""Classify fruit range from the station planner's unclamped stroke intervals."""
from dataclasses import dataclass
import math

from arm_geometry import EXT_TRAVEL_MM


NEXT_ROW_YAW_DEG = 20.0


@dataclass(frozen=True)
class StationReach:
    station_mm: float | None
    required_stroke_mm: tuple[float, float] | None
    grasp_window_verified: bool = False

    def __post_init__(self):
        _validate_interval(self.required_stroke_mm)
        if self.station_mm is not None and not math.isfinite(self.station_mm):
            raise ValueError('Expected a finite station position')


@dataclass(frozen=True)
class ReachDecision:
    status: str
    reason: str
    station_mm: float | None = None
    required_stroke_mm: tuple[float, float] | None = None


def _validate_interval(interval):
    if interval is None:
        return
    low, high = interval
    if not all(map(math.isfinite, interval)) or low > high:
        raise ValueError('Expected a finite ordered interval')


def classify_reach(stations, *, tree_yaw_deg=None, fruit_side=None, row_coverage_complete=False):
    """Evaluate only legal stop candidates from the planner.

    A missing interval preserves uncertainty at that candidate. Complete coverage
    means all possible legal stops for this target in the current row are covered.
    Positive horizontal tree yaw means the right side is farther from this row.
    """
    _validate_interval(tree_yaw_deg)
    if fruit_side not in (None, 'left', 'right'):
        raise ValueError('Unknown fruit side')
    stations = tuple(stations)
    near = [s for s in stations if s.station_mm is not None and s.grasp_window_verified
            and s.required_stroke_mm is not None
            and 0 <= s.required_stroke_mm[0] <= s.required_stroke_mm[1] <= EXT_TRAVEL_MM]
    if near:
        best = min(near, key=lambda s: (s.required_stroke_mm[1], s.station_mm))
        return ReachDecision('near', 'verified_stop_candidate', best.station_mm, best.required_stroke_mm)

    if not stations or any(s.required_stroke_mm is None for s in stations):
        return ReachDecision('reobserve', 'missing_station_geometry')
    best = min(stations, key=lambda s: s.required_stroke_mm[0])
    if best.required_stroke_mm[0] <= EXT_TRAVEL_MM:
        return ReachDecision('reobserve', 'stroke_or_grasp_window_unconfirmed', best.station_mm, best.required_stroke_mm)
    if not row_coverage_complete:
        return ReachDecision('far_at_observed_positions', 'remaining_current_row_not_resolved',
                             best.station_mm, best.required_stroke_mm)

    far_side = None
    if tree_yaw_deg is not None:
        if tree_yaw_deg[0] > NEXT_ROW_YAW_DEG:
            far_side = 'right'
        elif tree_yaw_deg[1] < -NEXT_ROW_YAW_DEG:
            far_side = 'left'
    if far_side is not None and far_side == fruit_side:
        return ReachDecision('defer_next_row', 'all_stops_overtravel_on_far_side',
                             best.station_mm, best.required_stroke_mm)
    return ReachDecision('far_in_current_row', 'all_stops_overtravel_without_next_row_evidence',
                         best.station_mm, best.required_stroke_mm)
