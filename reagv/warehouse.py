"""Directed SMAP roads, heading-aware travel times and forklift swept footprints."""

import heapq
import itertools
import json
import math
from base64 import b64decode
from bisect import bisect_left
from cmath import phase
from collections import defaultdict
from dataclasses import dataclass, field, replace
from functools import cached_property
from pathlib import Path

from shapely.geometry import MultiPoint, Polygon

from .model import park
from .motion import DEFAULT_MOTION, VehicleMotion, angle, turn_ms as turn_ms
from .speed import DEFAULT_SPEEDS, SpeedZone, ZoneIndex

HALF_LENGTH_M, HALF_WIDTH_M = 1.0, 0.5
CORNER_RADIUS_M = math.hypot(HALF_LENGTH_M, HALF_WIDTH_M)
SWEEP_RADIUS_M = CORNER_RADIUS_M / math.cos(math.pi / 64)
LONG_EDGE_M = 6.0
OCCUPANCY_BAND_M = 0.75
DEFAULT_HEADING_TOLERANCE_DEG = DEFAULT_MOTION.heading_tolerance_deg
SERVICE_ROLES = frozenset(("pickup", "dropoff"))


@dataclass(frozen=True)
class DeadEndAisle:
    mouth: str
    nodes: tuple[str, ...]  # 从巷口内侧到尽头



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


def smap_json_property(row, key):
    for prop in row.get("property", ()):
        if prop["key"] == key:
            try:
                raw = prop.get("stringValue") or b64decode(prop.get("value", ""), validate=True)
                if not isinstance(raw, (str, bytes)):
                    raise ValueError("需要 JSON 文本")
                return json.loads(raw) if raw.strip() else None
            except (TypeError, ValueError) as error:
                raise ValueError(f"{row.get('instanceName')!r} 的 {key} 配置无效") from error
    return None


def smap_bin_operations(row):
    tasks = smap_json_property(row, "binTask")
    if tasks is None:
        return None
    if not isinstance(tasks, list) or any(not isinstance(task, dict) for task in tasks):
        raise ValueError(f"货位 {row['instanceName']!r} 的 binTask 应为作业列表")
    roles = set()
    for task in tasks:
        for key, operation, role in (
            ("load", "ForkLoad", "pickup"),
            ("unload", "ForkUnload", "dropoff"),
        ):
            spec = task.get(key)
            if isinstance(spec, dict) and spec.get("operation") == operation:
                roles.add(role)
    return frozenset(roles)


def smap_speed_zones(areas):
    def mps(prop):
        value = prop.get("doubleValue", prop.get("stringValue", prop.get("int32Value")))
        limit = float(str(value).strip().removesuffix("m/s").strip())
        if not math.isfinite(limit) or limit <= 0:
            raise ValueError(f"限速须为有限的正数，收到 {value!r}")
        return limit

    for area in areas:
        props = {p["key"]: p for p in area.get("property", ())}
        try:
            if area["className"] == "SafeSpeedLimitArea":
                empty = loaded = mps(props["MaxSpeed"])
            elif area["className"] == "AdvancedArea" and props.keys() & {"maxspeed", "loadMaxSpeed"}:
                empty = mps(props["maxspeed"]) if "maxspeed" in props else math.inf
                loaded = mps(props["loadMaxSpeed"]) if "loadMaxSpeed" in props else empty
            else:
                continue
            polygon = Polygon([(p["x"], p["y"]) for p in area["posGroup"]])
            yield SpeedZone(polygon, empty, loaded)
        except (KeyError, ValueError, TypeError) as error:
            raise ValueError(f"无效的 SMAP 限速区域 {area.get('instanceName')!r}: {error}") from error


@dataclass(frozen=True)
class Edge:
    src: str
    dst: str
    controls: tuple
    length: float
    entry: float
    exit: float
    reverse: bool
    # 每项为弧长比例终点、空载限速和载货限速。无区域时使用车辆名义速度。
    speed_sections: tuple = ()
    _profiles: dict = field(default_factory=dict, init=False, repr=False, compare=False)

    def travel_profile(self, loaded, speeds=DEFAULT_SPEEDS):
        key = (loaded, speeds)
        if key not in self._profiles:
            nominal = speeds.nominal(self.reverse, loaded)
            previous = elapsed = 0.0
            knots = []
            last_speed = None
            for end, empty_cap, loaded_cap in self.speed_sections or ((1.0, math.inf, math.inf),):
                speed = min(nominal, loaded_cap if loaded else empty_cap)
                if previous and speed != last_speed:
                    knots.append((elapsed, previous))
                elapsed += (end - previous) * self.length * 1000 / speed
                previous, last_speed = end, speed
            timing = tuple((ms / elapsed, distance) for ms, distance in knots)
            self._profiles[key] = (max(1, math.ceil(elapsed)), timing)
        return self._profiles[key]

    def time(self, loaded, speeds=DEFAULT_SPEEDS):
        return self.travel_profile(loaded, speeds)[0]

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
        if start == end:
            return False
        axis = (end - start) / abs(end - start)
        offsets = [(p - start) / axis for p in self.controls]
        return all(abs(z.imag) < 1e-8 for z in offsets) and all(
            a.real <= b.real for a, b in itertools.pairwise(offsets)
        )

    def sweep(self, from_t, to_t, steering_offset=0.0):
        a, d = bezier(self.controls, from_t), bezier(self.controls, to_t)
        if self.straight:
            hull = MultiPoint(corners(a, self.entry) + corners(d, self.entry)).convex_hull
            if steering_offset:
                # During alignment a corner can move by at most this chord relative
                # to the tangent-aligned rectangle. Cover it in every time band.
                padding = 2 * CORNER_RADIUS_M * math.sin(steering_offset / 2)
                hull = hull.buffer(padding / math.cos(math.pi / 64), quad_segs=16)
            return hull
        # 用子曲线控制点的凸包覆盖行驶路径，再按车身外接半径扩张。
        span = to_t - from_t
        b = a + span * tangent(self.controls, from_t)
        c = d - span * tangent(self.controls, to_t)
        hull = MultiPoint([(p.real, p.imag) for p in (a, b, c, d)]).convex_hull
        return hull.buffer(SWEEP_RADIUS_M, quad_segs=16)

    @cached_property
    def band_boundaries(self):
        # 按等弧长切分车身扫掠范围，以便车辆驶过后逐段释放。
        count = math.ceil(self.length / OCCUPANCY_BAND_M)
        return tuple(self.parameter(i / count) for i in range(count + 1))

    @cached_property
    def bands(self):
        return tuple(self.sweep(a, b) for a, b in itertools.pairwise(self.band_boundaries))


class Warehouse:
    def __init__(
        self, points, headings, stations, bins, edges, free_heading=(),
        *, bin_operations=None, standby_points=(), speed_zones=(), no_turn_nodes=(), no_turn_edges=(),
        heading_tolerance_deg=DEFAULT_HEADING_TOLERANCE_DEG,
    ):
        self.points, self.headings = points, headings
        self.bins = dict(bins)
        native_stations = set(stations).intersection(points)
        # 独立工位默认可取可放。绑定了货位的节点从各货位汇总作业能力。
        self.station_operations = dict.fromkeys(native_stations.difference(self.bins.values()), SERVICE_ROLES)
        self.bin_operations = {}
        declared = bin_operations or {}
        for name, node in self.bins.items():
            roles = declared.get(name)
            if roles is None:
                roles = SERVICE_ROLES if node in native_stations else frozenset()
            roles = frozenset(roles)
            if not roles <= SERVICE_ROLES:
                raise ValueError(f"货位 {name!r} 包含未知的装卸作业 {roles - SERVICE_ROLES}")
            self.bin_operations[name] = roles
            if roles and node in points:
                self.station_operations[node] = self.station_operations.get(node, frozenset()) | roles
        self.stations = set(self.station_operations)
        self.free_heading = set(free_heading)
        self.standby_points = dict(standby_points)
        self.no_turn_nodes = frozenset(no_turn_nodes)
        self.no_turn_edges = frozenset(no_turn_edges)
        # Older scenarios supplied the fleet default through mapSettings.
        self.default_motion = VehicleMotion(heading_tolerance_deg=heading_tolerance_deg)
        self.edges = {}
        zone_index = ZoneIndex(speed_zones)
        for e in edges:
            if zone_index.zones:
                samples = (
                    (e.controls[0], e.controls[-1]) if e.straight
                    else (bezier(e.controls, i / 32) for i in range(33))
                )
                e = replace(e, speed_sections=zone_index.along(samples))
            self.edges[e.src, e.dst] = e
        self.outgoing, self.incoming = defaultdict(list), defaultdict(list)
        for edge in self.edges.values():
            self.outgoing[edge.src].append(edge)
            self.incoming[edge.dst].append(edge)
        self._routes, self._shapes = {}, {}
        self._steering_bands = {}
        self.aisle_at = self._find_dead_end_aisles()
        self.no_turn_lane_at = self._find_no_turn_lanes()

    def _find_no_turn_lanes(self):
        """Index bidirectional chains where both directions require forward travel."""
        neighbours = {
            node: {
                e.dst for e in self.outgoing[node]
                if e.dst != node and e.dst in self.no_turn_nodes and not e.reverse
                and (other := self.edges.get((e.dst, node))) is not None and not other.reverse
            }
            for node in self.no_turn_nodes
        }
        membership, seen = {}, set()
        for end in sorted(neighbours):
            if end in seen or len(neighbours[end]) != 1:
                continue
            chain = [end, next(iter(neighbours[end]))]
            while len(neighbours[chain[-1]]) == 2:
                chain.append(next(iter(neighbours[chain[-1]] - {chain[-2]})))
            if len(neighbours[chain[-1]]) != 1:
                continue
            if any(
                {e.dst for e in self.outgoing[node]} | {e.src for e in self.incoming[node]}
                != {before, after}
                for before, node, after in zip(chain, chain[1:], chain[2:])
            ):
                continue
            seen.update(chain)
            lane = tuple(chain)
            membership.update((node, lane) for node in lane)
        return membership

    def no_turn_direction(self, lane, step):
        if step.kind == "drive":
            if step.src in lane and step.dst in lane:
                return lane.index(step.src) < lane.index(step.dst)
            if step.dst in (lane[0], lane[-1]):
                return step.dst == lane[0]
            if step.src in (lane[0], lane[-1]):
                return step.src == lane[-1]
        # A stopped vehicle retains the direction of its body. Use the local
        # tangent so the same test works on a chain that bends.
        node = step.src if step.src in lane else step.dst
        index = lane.index(node)
        if index < len(lane) - 1:
            forward = self.edges[node, lane[index + 1]].entry
        else:
            forward = self.edges[lane[index - 1], node].exit
        heading = step.heading if node == step.src else step.end_heading
        return abs(angle(heading, forward)) < math.pi / 2

    def _find_dead_end_aisles(self):
        """Find bidirectional terminal service lanes without parking or branches."""
        neighbours = defaultdict(set)
        for src, dst in self.edges:
            if src != dst:
                neighbours[src].add(dst)
                neighbours[dst].add(src)
        by_node = {}
        for end, adjacent in neighbours.items():
            if len(adjacent) != 1:
                continue
            branch = [end, next(iter(adjacent))]
            while len(neighbours[branch[-1]]) == 2:
                branch.append(next(iter(neighbours[branch[-1]] - {branch[-2]})))
            interior = set(branch[:-1])
            if (len(neighbours[branch[-1]]) < 3
                    or len(self.stations & interior) < 2
                    or not self.standby_points.keys().isdisjoint(interior)):
                continue
            if not all((a, b) in self.edges and (b, a) in self.edges
                       for a, b in itertools.pairwise(branch)):
                continue
            aisle = DeadEndAisle(branch[-1], tuple(reversed(branch[:-1])))
            by_node.update(dict.fromkeys(aisle.nodes, aisle))
        return by_node

    def blocks_aisle_mouth(self, aisle, pose):
        heading = self.edges[aisle.nodes[0], aisle.mouth].exit
        return self.conflicts(park(aisle.mouth, heading, 0), pose)

    def leave_aisle(self, aisle, node, heading, at, *, motion, job=None):
        """Build an empty vehicle's route all the way past the mouth."""
        outward = dict(zip(aisle.nodes, (aisle.mouth, *aisle.nodes)))

        def extend(here, direction, ready, steps, visited):
            edges = (self.edges[here, outward[here]],) if here in outward else self.outgoing[here]
            for edge in edges:
                if edge.dst in visited or (here not in outward and edge.dst in outward):
                    continue
                motion_steps = self.move(edge, direction, False, False, ready, job, motion=motion)
                if not motion_steps:
                    continue
                last = motion_steps[-1]
                route = steps + motion_steps
                if last.dst in outward or self.blocks_aisle_mouth(aisle, park(last.dst, last.end_heading, last.end)):
                    yield from extend(last.dst, last.end_heading, last.end, route, visited | {last.dst})
                else:
                    yield route

        return extend(node, heading, at, (), {node})

    @classmethod
    def load(cls, path, *, heading_tolerance_deg=DEFAULT_HEADING_TOLERANCE_DEG):
        data = json.loads(Path(path).read_bytes())

        def xy(p):
            return complex(p["x"], p["y"])

        no_turn_nodes, no_turn_edges = set(), set()
        points, headings, stations, free_heading, standby_points = {}, {}, set(), set(), {}
        for p in data["advancedPointList"]:
            name = p["instanceName"]
            points[name], headings[name] = xy(p["pos"]), p.get("dir", 0.0)
            if p.get("ignoreDir"):
                free_heading.add(name)
            kind = p["className"]
            if kind == "ActionPoint":
                stations.add(name)
            properties = smap_json_property(p, "M4define") or {}
            if properties.get("rotateNotAllowed"):
                no_turn_nodes.add(name)
            if kind == "ChargePoint":
                standby_points[name] = "charge"
            elif kind == "ParkPoint" or properties.get("parkAllowed"):
                standby_points[name] = "park"
        bins, operations = {}, {}
        for group in data.get("binLocationsList", ()):
            for row in group["binLocationList"]:
                name = row["instanceName"]
                bins[name] = row["pointName"]
                operations[name] = smap_bin_operations(row)
        edges = []
        for row in data["advancedCurveList"]:
            src, dst = (row[k]["instanceName"] for k in ("startPos", "endPos"))
            if (smap_json_property(row, "M4define") or {}).get("rotateNotAllowed"):
                no_turn_edges.add((src, dst))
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
            points, headings, stations, bins, edges, free_heading, bin_operations=operations,
            standby_points=standby_points,
            speed_zones=smap_speed_zones(data.get("advancedAreaList", ())),
            no_turn_nodes=no_turn_nodes, no_turn_edges=no_turn_edges,
            heading_tolerance_deg=heading_tolerance_deg,
        )

    def _vehicle_motion(self, motion, speeds):
        model = self.default_motion if motion is None else motion
        return model if speeds is None else replace(model, speeds=speeds)

    def alignment_ms(self, node, heading, target, *, motion=None):
        """Stationary time needed to join a moving road segment at this node."""
        model = self.default_motion if motion is None else motion
        return model.pivot_ms(heading, target, node not in self.no_turn_nodes, distance=math.inf)

    def entry_ms(self, edge, heading, *, motion=None):
        model = self.default_motion if motion is None else motion
        return model.entry_ms(edge, heading, edge.src not in self.no_turn_nodes)

    def goal_pose(self, node, heading, *, motion=None, arriving=None):
        model = self.default_motion if motion is None else motion
        target = None if node in self.free_heading else self.headings[node]
        return model.goal_pose(heading, target, node not in self.no_turn_nodes,
                               arriving.length if arriving is not None else 0.0)

    def goal_alignment_ms(self, node, heading, *, motion=None):
        return self.goal_pose(node, heading, motion=motion).turn_ms

    def finish_cost(self, node, heading, onward, speeds=None, arriving=None, *, motion=None):
        motion = self._vehicle_motion(motion, speeds)
        pose = self.goal_pose(node, heading, motion=motion, arriving=arriving)
        if onward is None or not math.isfinite(pose.turn_ms):
            return pose.turn_ms
        return pose.turn_ms + self.trip_time(node, pose.final_heading, onward, True, motion=motion)

    def can_finish(self, node, heading, goal, onward=None, speeds=None, arriving=None, *, motion=None):
        return node == goal and math.isfinite(
            self.finish_cost(node, heading, onward, speeds, arriving, motion=motion)
        )

    def station(self, value, role=None):
        if not isinstance(value, str) or not value:
            raise ValueError("订单需要提供货位名或工位节点 ID")
        if value in self.bins:
            node, roles = self.bins[value], self.bin_operations[value]
        else:
            node = value.removeprefix("fork:")
            roles = self.station_operations.get(node, frozenset())
        if node not in self.points:
            raise ValueError(f"未登记的装卸工位: {value} (导航点 {node!r} 不存在)")
        if not roles:
            raise ValueError(f"未登记的装卸工位: {value}")
        if role is not None and role not in roles:
            label = {"pickup": "取货", "dropoff": "放货"}.get(role, role)
            raise ValueError(f"{value} 未配置{label}作业")
        return node

    def suffix(self, goal, loaded, closed=frozenset(), *, motion=None, speeds=None, onward=None):
        """Cost from the end of each directed edge, retaining its arrival heading."""
        motion = self._vehicle_motion(motion, speeds)
        key = (goal, loaded, closed, motion, onward)
        if key in self._routes:
            return self._routes[key]
        costs, queue = {}, []
        # 反向 Dijkstra 以有向边为状态，保留到达节点时的车头朝向。
        for e in self.incoming[goal]:
            cost = self.finish_cost(goal, e.exit, onward, arriving=e, motion=motion)
            if math.isfinite(cost):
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
                    duration = motion.travel_ms(e, p.exit, loaded, src not in self.no_turn_nodes)
                    if math.isfinite(duration):
                        heapq.heappush(queue, (cost + duration, p.src, src))
        # 不同车辆能力对应不同的可行衔接和用时，分别缓存。
        if len(self._routes) >= 40:
            del self._routes[next(iter(self._routes))]
        self._routes[key] = costs
        return costs

    def routes(self, node, heading, goal, loaded, closed=frozenset(), *,
               motion=None, speeds=None, onward=None, allow_retrace=False, max_extra_ms=math.inf):
        """Price each first edge by a route that can usefully continue from it."""
        motion = self._vehicle_motion(motion, speeds)
        costs = self.suffix(goal, loaded, closed, motion=motion, onward=onward)

        def exits(src, direction):
            for edge in self.outgoing[src]:
                key = (src, edge.dst)
                if key not in costs or f"edge:{src}>{edge.dst}" in closed or f"node:{edge.dst}" in closed:
                    continue
                duration = motion.travel_ms(edge, direction, loaded, src not in self.no_turn_nodes)
                if math.isfinite(duration):
                    yield key, duration

        departures = dict(exits(node, heading))
        shortest_tail = min((costs[key] for key in departures), default=math.inf)
        fastest = min((t + costs[key] for key, t in departures.items()), default=math.inf)
        limit = fastest + max_extra_ms

        def detour_cost(first):
            # 同一条有向边的终点与到达朝向固定。给可直接驶出的边预置最早到达时间，
            # 这样 A* 会淘汰较晚回到同一行驶状态的绕圈，同时保留能打开新方向的回访。
            earliest = departures.copy()
            elapsed = earliest[first]
            queue = [(elapsed + costs[first], elapsed, first)]
            best = math.inf
            while queue:
                estimate, elapsed, key = heapq.heappop(queue)
                if estimate >= best or estimate > limit:
                    break
                if elapsed != earliest[key]:
                    continue
                # 再走任一起始出边都比当前最短续程更长，可直接采用缓存的续程。
                if costs[key] <= shortest_tail:
                    return estimate
                edge = self.edges[key]
                if edge.dst == goal:
                    finish = self.finish_cost(goal, edge.exit, onward, arriving=edge, motion=motion)
                    best = min(best, elapsed + finish)
                for following, duration in exits(edge.dst, edge.exit):
                    arrival = elapsed + duration
                    if arrival < earliest.get(following, math.inf):
                        earliest[following] = arrival
                        heapq.heappush(queue, (arrival + costs[following], arrival, following))
            return best

        options = []
        for key, duration in departures.items():
            total = duration + costs[key]
            if total > limit:
                continue
            if not allow_retrace and costs[key] > shortest_tail:
                total = detour_cost(key)
            if math.isfinite(total) and total <= limit:
                options.append((total, self.edges[key]))
        return sorted(options, key=lambda item: (item[0], item[1].dst))

    def trip_time(self, node, heading, goal, loaded, *, motion=None, speeds=None, onward=None):
        motion = self._vehicle_motion(motion, speeds)
        if node == goal:
            cost = self.finish_cost(goal, heading, onward, motion=motion)
            if math.isfinite(cost):
                return cost
        # Only the minimum is needed here. A dominated round trip cannot improve it.
        routes = self.routes(node, heading, goal, loaded, motion=motion, onward=onward, allow_retrace=True)
        return routes[0][0] if routes else math.inf

    def transport_time(self, node, heading, pickup, dropoff, speeds=None, *, motion=None):
        return self.trip_time(node, heading, pickup, False, motion=motion, speeds=speeds, onward=dropoff)

    def move(self, e, heading, loaded, terminal, start, job, *, motion=None, speeds=None):
        motion = self._vehicle_motion(motion, speeds)
        if terminal:
            arrival = self.goal_pose(e.dst, e.exit, motion=motion, arriving=e)
        else:
            arrival = motion.goal_pose(e.exit, target=None, turn_allowed=False)
        return motion.traverse(e, heading, loaded, start, job,
                               entry_turn_allowed=e.src not in self.no_turn_nodes, arrival=arrival)

    def departures(self, dock, heading, start, job, *, motion=None, speeds=None):
        """Reserve enough outgoing road for the whole vehicle to clear the dock."""
        station = park(dock, heading, start)
        motion = self._vehicle_motion(motion, speeds)

        def extend(node, direction, at, steps, visited):
            for edge in self.outgoing[node]:
                if edge.dst in visited:
                    continue
                steps_out = self.move(edge, direction, False, False, at, job, motion=motion)
                if not steps_out:
                    continue
                route = steps + tuple(replace(s, dock=dock) for s in steps_out)
                last = route[-1]
                # 若出口处停车仍覆盖卸货工位，就继续沿有向边找下一段。
                if self.conflicts(station, park(last.dst, last.end_heading, last.end)):
                    yield from extend(
                        last.dst, last.end_heading, last.end, route, visited | {last.dst}
                    )
                else:
                    yield route

        return extend(dock, heading, start, (), {dock})

    def aisle_departures(self, aisle, dock, heading, start, job, *, motion):
        """Extend each way to clear the dock to the first pose outside the aisle."""
        for steps in self.departures(dock, heading, start, job, motion=motion):
            last = steps[-1]
            pose = park(last.dst, last.end_heading, last.end)
            if last.dst not in aisle.nodes and not self.blocks_aisle_mouth(aisle, pose):
                yield steps
                continue
            for exit_steps in self.leave_aisle(
                aisle, last.dst, last.end_heading, last.end, motion=motion, job=job
            ):
                yield steps + exit_steps

    def shape(self, s):
        """2 × 1 m vehicle. Curves use a conservative control-hull envelope."""
        key = (
            s.kind if s.kind in {"drive", "turn"} else "park",
            s.src,
            s.dst,
            s.heading,
            s.end_heading,
            s.tracking_bound_rad,
        )
        if key in self._shapes:
            return self._shapes[key]
        center = self.points[s.src]
        if s.kind == "drive":
            edge = self.edges[s.src, s.dst]
            shape = edge.sweep(0, 1, self.steering_offset(edge, s))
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

    @staticmethod
    def steering_offset(edge, step):
        if step.tracking_bound_rad is not None:
            return step.tracking_bound_rad
        # Older recorded drives used interpolation between their endpoint offsets.
        return max(abs(angle(edge.entry, step.heading)), abs(angle(edge.exit, step.end_heading)))

    def windows(self, s, *, following=False):
        if s.kind != "drive":
            return ((s.start, s.end, self.shape(s)),)
        edge = self.edges[s.src, s.dst]
        threshold = OCCUPANCY_BAND_M if following else LONG_EDGE_M
        if edge.length <= threshold:
            return ((s.start, s.end, self.shape(s)),)
        offset = self.steering_offset(edge, s)
        if offset and edge.straight:
            key = (edge.src, edge.dst, offset)
            if key not in self._steering_bands:
                self._steering_bands[key] = tuple(
                    edge.sweep(a, b, offset) for a, b in itertools.pairwise(edge.band_boundaries)
                )
            bands = self._steering_bands[key]
        else:
            bands = edge.bands
        n = len(bands)
        boundaries = [s.offset_at(i / n) for i in range(n + 1)]
        return tuple(
            (
                s.start + math.floor(left),
                s.start + math.ceil(right),
                shape,
            )
            for (left, right), shape in zip(itertools.pairwise(boundaries), bands)
        )

    def _following_pair(self, a, b):
        if a.kind != "drive" or b.kind != "drive" or (a.src, a.dst) == (b.dst, b.src):
            return False
        if (a.src, a.dst) == (b.src, b.dst):
            return True
        if b.dst == a.src:
            a, b = b, a
        if a.dst != b.src:
            return False
        incoming = self.edges[a.src, a.dst].controls
        outgoing = self.edges[b.src, b.dst].controls
        approach = tangent(incoming, 1) or (incoming[-1] - incoming[0])
        departure = tangent(outgoing, 0) or (outgoing[-1] - outgoing[0])
        scale = abs(approach) * abs(departure)
        # 相连车道在接点的切线方向相差最多 60°，才按同向跟车处理。
        return scale > 0 and (approach.conjugate() * departure).real >= 0.5 * scale

    def conflict_windows(self, a, b):
        # 离站动作携带的工位占用优先，用整段时间保护该工位。
        if self.shared_dock(a, b):
            yield a.start, a.end, b.start, b.end
            return
        following = self._following_pair(a, b)
        left = self.windows(a, following=following)
        right = self.windows(b, following=following)
        if len(left) == len(right) == 1:
            if self.conflicts(a, b):
                yield a.start, a.end, b.start, b.end
        elif self.shape(a).intersects(self.shape(b)):
            for a0, a1, sa in left:
                for b0, b1, sb in right:
                    if sa.intersects(sb):
                        yield a0, a1, b0, b1
