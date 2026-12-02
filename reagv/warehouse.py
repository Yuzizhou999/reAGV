"""Directed SMAP roads, heading-aware travel times and forklift swept footprints."""

import heapq
import itertools
import json
import math
from bisect import bisect_left
from cmath import phase
from collections import defaultdict
from dataclasses import dataclass, replace
from functools import cached_property
from pathlib import Path

from shapely.geometry import MultiPoint, Polygon

from .model import Action, park

HALF_LENGTH_M, HALF_WIDTH_M = 1.0, 0.5
CORNER_RADIUS_M = math.hypot(HALF_LENGTH_M, HALF_WIDTH_M)
SWEEP_RADIUS_M = CORNER_RADIUS_M / math.cos(math.pi / 64)
LONG_EDGE_M = 6.0


def angle(a, b):
    return (b - a + math.pi) % math.tau - math.pi


def turn_ms(a, b):
    radians = abs(angle(a, b))
    return 0 if radians < math.radians(0.001) else math.ceil(1000 * radians / (math.pi / 2))


def corners(center, heading):
    axis = complex(math.cos(heading), math.sin(heading))
    points = [
        center + axis * complex(x * HALF_LENGTH_M, y * HALF_WIDTH_M)
        for x, y in ((1, 1), (-1, 1), (-1, -1), (1, -1))
    ]
    return [(p.real, p.imag) for p in points]


def bezier(controls, t):
    a, b, c, d = controls
    u = 1 - t
    return a * u**3 + 3 * b * t * u**2 + 3 * c * t * t * u + d * t**3


def tangent(controls, t):
    a, b, c, d = controls
    u = 1 - t
    return (b - a) * u * u + 2 * (c - b) * t * u + (d - c) * t * t


@dataclass(frozen=True)
class Edge:
    src: str
    dst: str
    controls: tuple
    length: float
    entry: float
    exit: float
    reverse: bool

    def time(self, loaded):
        speed = (0.8 if loaded else 1.0) if self.reverse else (1.0 if loaded else 1.5)
        return max(1, math.ceil(1000 * self.length / speed))

    @cached_property
    def arc(self):
        samples = [bezier(self.controls, i / 32) for i in range(33)]
        return tuple(
            itertools.accumulate((abs(b - a) for a, b in itertools.pairwise(samples)), initial=0)
        )

    def parameter(self, fraction):
        # 用累计弧长反查曲线参数，让分段位置对应实际行驶距离比例。
        if fraction <= 0:
            return 0.0
        if fraction >= 1:
            return 1.0
        length = self.arc[-1] * fraction
        i = bisect_left(self.arc, length)
        return (i - 1 + (length - self.arc[i - 1]) / (self.arc[i] - self.arc[i - 1])) / 32

    @cached_property
    def straight(self):
        start, *_, end = self.controls
        axis = (end - start) / abs(end - start)
        offsets = [(p - start) / axis for p in self.controls]
        return all(abs(z.imag) < 1e-8 for z in offsets) and all(
            a.real <= b.real for a, b in itertools.pairwise(offsets)
        )

    def sweep(self, from_t, to_t):
        a, d = bezier(self.controls, from_t), bezier(self.controls, to_t)
        if self.straight:
            return MultiPoint(corners(a, self.entry) + corners(d, self.entry)).convex_hull
        # 用子曲线控制点的凸包覆盖行驶路径，再按车身外接半径扩张。
        span = to_t - from_t
        b = a + span * tangent(self.controls, from_t)
        c = d - span * tangent(self.controls, to_t)
        hull = MultiPoint([(p.real, p.imag) for p in (a, b, c, d)]).convex_hull
        return hull.buffer(SWEEP_RADIUS_M, quad_segs=16)

    @cached_property
    def bands(self):
        # 长边按约 0.75 米等弧长切分，以便车辆驶过后逐段释放。
        count = math.ceil(self.length / 0.75)
        boundaries = [self.parameter(i / count) for i in range(count + 1)]
        return tuple(self.sweep(a, b) for a, b in itertools.pairwise(boundaries))


class Warehouse:
    def __init__(
        self, points, headings, stations, bins, edges, free_heading=(), *, standby_points=()
    ):
        self.points, self.headings = points, headings
        self.stations, self.bins = stations, bins
        self.free_heading = set(free_heading)
        self.standby_points = dict(standby_points)
        self.edges = {(e.src, e.dst): e for e in edges}
        self.outgoing, self.incoming = defaultdict(list), defaultdict(list)
        for edge in self.edges.values():
            self.outgoing[edge.src].append(edge)
            self.incoming[edge.dst].append(edge)
        self._routes, self._shapes = {}, {}

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_bytes())

        def xy(p):
            return complex(p["x"], p["y"])

        points, headings, stations, free_heading, standby_points = {}, {}, set(), set(), {}
        for p in data["advancedPointList"]:
            name = p["instanceName"]
            points[name], headings[name] = xy(p["pos"]), p.get("dir", 0.0)
            if p.get("ignoreDir"):
                free_heading.add(name)
            kind = p["className"]
            if kind == "ActionPoint":
                stations.add(name)
            flags = next(
                (
                    prop.get("stringValue")
                    for prop in p.get("property", ())
                    if prop["key"] == "M4define"
                ),
                "{}",
            )
            if kind == "ChargePoint":
                standby_points[name] = "charge"
            elif kind == "ParkPoint" or json.loads(flags or "{}").get("parkAllowed"):
                standby_points[name] = "park"
        bins = {
            b["instanceName"]: b["pointName"]
            for g in data["binLocationsList"]
            for b in g["binLocationList"]
        }
        edges = []
        for row in data["advancedCurveList"]:
            src, dst = (row[k]["instanceName"] for k in ("startPos", "endPos"))
            a, b, c, d = points[src], xy(row["controlPos1"]), xy(row["controlPos2"]), points[dst]
            controls = (a, b, c, d)
            samples = [bezier(controls, i / 32) for i in range(33)]
            length = sum(abs(y - x) for x, y in itertools.pairwise(samples))
            reverse = any(p["key"] == "direction" and p["int32Value"] == 1 for p in row["property"])
            # 倒行仍沿地图有向边移动，车头与行进切线相反。
            offset = math.pi if reverse else 0
            entry = phase((b - a) or (d - a)) + offset
            exit_heading = phase((d - c) or (d - a)) + offset
            edges.append(Edge(src, dst, controls, length, entry, exit_heading, reverse))
        return cls(
            points, headings, stations, bins, edges, free_heading, standby_points=standby_points
        )

    def station(self, value):
        name = self.bins.get(value, value.removeprefix("fork:"))
        if name not in self.stations:
            raise ValueError(f"未登记的装卸工位: {value}")
        return name

    def suffix(self, goal, loaded, closed=frozenset()):
        """Cost from the end of each directed edge, retaining its arrival heading."""
        key = (goal, loaded, closed)
        if key in self._routes:
            return self._routes[key]
        costs, queue = {}, []
        # 反向 Dijkstra 以有向边为状态，保留到达节点时的车头朝向。
        for e in self.incoming[goal]:
            cost = 0 if goal in self.free_heading else turn_ms(e.exit, self.headings[goal])
            heapq.heappush(queue, (cost, e.src, e.dst))
        while queue:
            cost, src, dst = heapq.heappop(queue)
            if (src, dst) in costs:
                continue
            costs[src, dst] = cost
            if f"edge:{src}>{dst}" in closed or f"node:{dst}" in closed:
                continue
            e = self.edges[src, dst]
            for p in self.incoming[src]:
                if (p.src, src) not in costs:
                    # 从上一条边末端到当前边末端，需要转向再驶过当前边。
                    weight = e.time(loaded) + turn_ms(p.exit, e.entry)
                    heapq.heappush(queue, (cost + weight, p.src, src))
        # 缓存按目标、载荷和关闭资源区分，达到上限时淘汰最早插入的一项。
        if len(self._routes) >= 40:
            del self._routes[next(iter(self._routes))]
        self._routes[key] = costs
        return costs

    def routes(self, node, heading, goal, loaded, closed=frozenset()):
        costs = self.suffix(goal, loaded, closed)
        options = []
        for e in self.outgoing[node]:
            if f"edge:{node}>{e.dst}" in closed or f"node:{e.dst}" in closed:
                continue
            rest = costs.get((node, e.dst))
            if rest is not None:
                # 首段用车辆当前朝向计入转向耗时，再加上行驶和剩余时间。
                options.append((turn_ms(heading, e.entry) + e.time(loaded) + rest, e))
        return sorted(options, key=lambda item: (item[0], item[1].dst))

    def trip_time(self, node, heading, goal, loaded):
        if node == goal:
            return 0 if goal in self.free_heading else turn_ms(heading, self.headings[goal])
        routes = self.routes(node, heading, goal, loaded)
        return routes[0][0] if routes else math.inf

    def move(self, e, heading, loaded, terminal, start, job):
        actions = []

        def turn(node, a, b, at):
            ms = turn_ms(a, b)
            if ms:
                actions.append(Action("turn", node, node, a, b, at, at + ms, job))
            return at + ms

        start = turn(e.src, heading, e.entry, start)
        end = start + e.time(loaded)
        actions.append(Action("drive", e.src, e.dst, e.entry, e.exit, start, end, job))
        if terminal and e.dst not in self.free_heading:
            turn(e.dst, e.exit, self.headings[e.dst], end)
        return tuple(actions)

    def departures(self, dock, heading, start, job):
        """Reserve enough outgoing road for the whole vehicle to clear the dock."""
        station = park(dock, heading, start)

        def extend(node, direction, at, steps, visited):
            for edge in self.outgoing[node]:
                if edge.dst in visited:
                    continue
                motion = self.move(edge, direction, False, False, at, job)
                route = steps + tuple(replace(s, dock=dock) for s in motion)
                last = route[-1]
                # 若出口处停车仍覆盖卸货工位，就继续沿有向边找下一段。
                if self.conflicts(station, park(last.dst, last.end_heading, last.end)):
                    yield from extend(
                        last.dst, last.end_heading, last.end, route, visited | {last.dst}
                    )
                else:
                    yield route

        return extend(dock, heading, start, (), {dock})

    def shape(self, s):
        """2 × 1 m vehicle. Curves use a conservative control-hull envelope."""
        key = (
            s.kind if s.kind in {"drive", "turn"} else "park",
            s.src,
            s.dst,
            s.heading,
            s.end_heading,
        )
        if key in self._shapes:
            return self._shapes[key]
        center = self.points[s.src]
        if s.kind == "drive":
            shape = self.edges[s.src, s.dst].sweep(0, 1)
        elif s.kind == "turn":
            delta = angle(s.heading, s.end_heading)
            n = max(1, math.ceil(abs(delta) / math.radians(10)))
            vertices = [p for i in range(n + 1) for p in corners(center, s.heading + delta * i / n)]
            padding = CORNER_RADIUS_M * (1 - math.cos(delta / (2 * n)))
            shape = MultiPoint(vertices).convex_hull.buffer(
                padding / math.cos(math.pi / 64), quad_segs=16
            )
        else:
            shape = Polygon(corners(center, s.heading))
        self._shapes[key] = shape
        return shape

    def conflicts(self, a, b):
        # 按整段比较时共用导航端点即视为冲突，随后检查工位和车身扫掠。
        if a.src == b.src or a.src == b.dst or a.dst == b.src or a.dst == b.dst:
            return True
        if self.shared_dock(a, b):
            return True
        return self.shape(a).intersects(self.shape(b))

    @staticmethod
    def shared_dock(a, b):
        return (a.dock and a.dock in (b.src, b.dst, b.dock)) or (
            b.dock and b.dock in (a.src, a.dst)
        )

    def windows(self, s):
        if s.kind != "drive" or self.edges[s.src, s.dst].length <= LONG_EDGE_M:
            return ((s.start, s.end, self.shape(s)),)
        bands = self.edges[s.src, s.dst].bands
        duration = s.end - s.start
        n = len(bands)
        # 用动作实际耗时映射子段窗口，向外取整以覆盖毫秒间的边界。
        return tuple(
            (
                s.start + math.floor(i * duration / n),
                min(s.end, s.start + math.ceil((i + 1) * duration / n)),
                shape,
            )
            for i, shape in enumerate(bands)
        )

    def conflict_windows(self, a, b):
        # 离站动作携带的工位占用优先，用整段时间保护该工位。
        if self.shared_dock(a, b):
            yield a.start, a.end, b.start, b.end
            return
        left, right = self.windows(a), self.windows(b)
        if len(left) == len(right) == 1:
            if self.conflicts(a, b):
                yield a.start, a.end, b.start, b.end
        elif self.shape(a).intersects(self.shape(b)):
            for a0, a1, sa in left:
                for b0, b1, sb in right:
                    if sa.intersects(sb):
                        yield a0, a1, b0, b1
