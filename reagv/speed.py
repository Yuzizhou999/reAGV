"""Vehicle speeds, spatial speed limits and distance/time interpolation."""

from dataclasses import dataclass
from itertools import chain, pairwise
from math import inf, isfinite

from shapely.geometry import LineString, Point, Polygon
from shapely.strtree import STRtree


@dataclass(frozen=True)
class DriveSpeeds:
    empty_forward: float = 1.5
    loaded_forward: float = 1.0
    empty_reverse: float = 1.0
    loaded_reverse: float = 0.8

    def __post_init__(self):
        if not all(isfinite(v) and v > 0 for v in vars(self).values()):
            raise ValueError("车辆行驶速度须为有限的正数（米/秒）")

    def nominal(self, reverse, loaded):
        if reverse:
            return self.loaded_reverse if loaded else self.empty_reverse
        return self.loaded_forward if loaded else self.empty_forward


DEFAULT_SPEEDS = DriveSpeeds()


@dataclass(frozen=True)
class SpeedZone:
    polygon: Polygon
    empty_mps: float
    loaded_mps: float

    def __post_init__(self):
        if self.polygon.is_empty or not self.polygon.is_valid or self.polygon.area <= 0:
            raise ValueError("限速区域需要有效的多边形")
        if not (self.empty_mps > 0 and self.loaded_mps > 0):
            raise ValueError("区域限速须为正数（米/秒）")


def _line_parts(geometry):
    if geometry.is_empty:
        return
    if geometry.geom_type == "LineString":
        yield geometry
    elif hasattr(geometry, "geoms"):
        for part in geometry.geoms:
            yield from _line_parts(part)


class ZoneIndex:
    """Clip directed centerlines once when compiling the road network."""

    def __init__(self, zones):
        self.zones = tuple(zones)
        self.index = STRtree([z.polygon for z in self.zones])

    def along(self, samples):
        line = LineString([(p.real, p.imag) for p in samples])
        candidates = self.index.query(line, predicate="intersects")
        if not len(candidates) or not line.length:
            return ()

        intervals = []
        for i in candidates:
            zone = self.zones[i]
            if zone.polygon.covers(line):
                intervals.append((0.0, 1.0, zone))
                continue
            # Clip each chord separately so repeated visits to the same location
            # retain their own distance along a curved or self-crossing road.
            offset = 0.0
            for a, b in pairwise(line.coords):
                chord = LineString((a, b))
                for part in _line_parts(chord.intersection(zone.polygon)):
                    ends = (part.coords[0], part.coords[-1])
                    left, right = sorted(chord.project(Point(p)) for p in ends)
                    start = (offset + left) / line.length
                    end = min(1.0, (offset + right) / line.length)
                    if end > start:
                        intervals.append((start, end, zone))
                offset += chord.length
        if not intervals:
            return ()

        bounds = {0.0, 1.0}
        for start, end, _ in intervals:
            bounds.update((start, end))
        sections = []
        for start, end in pairwise(sorted(bounds)):
            mid = (start + end) / 2
            active = [zone for left, right, zone in intervals if left <= mid < right]
            empty = min((z.empty_mps for z in active), default=inf)
            loaded = min((z.loaded_mps for z in active), default=inf)
            if sections and sections[-1][1:] == (empty, loaded):
                sections.pop()
            sections.append((end, empty, loaded))
        return tuple(sections)


def interpolate(fraction, timing, *, inverse=False):
    """Interpolate normalized (time, distance) points and return value and slope."""
    if not timing:
        return fraction, 1.0
    x0 = y0 = 0.0
    for time, distance in chain(timing, ((1.0, 1.0),)):
        x1, y1 = (distance, time) if inverse else (time, distance)
        if fraction < x1 or x1 == 1:
            slope = (y1 - y0) / (x1 - x0)
            value = 1.0 if fraction == 1.0 else y0 + (fraction - x0) * slope
            return value, slope
        x0, y0 = x1, y1
