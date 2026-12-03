"""Vehicle-side motion estimates used for routing and reservations in the simulator."""

import math
from dataclasses import dataclass, replace

from .speed import DEFAULT_SPEEDS, DriveSpeeds, interpolate


def angle(a, b):
    return (b - a + math.pi) % math.tau - math.pi


# Numerical equality, including equivalent headings on either side of ±π.
ANGLE_EPS = 1e-12


def turn_ms(a, b):
    delta = abs(angle(a, b))
    return 0 if delta <= ANGLE_EPS else math.ceil(1000 * delta / (math.pi / 2))


@dataclass(frozen=True, slots=True)
class Action:
    # 朝向以弧度表示，占用采用仿真毫秒的半开区间 [start, end)。
    kind: str  # 动作类型，如行驶、转向、等待、装货或卸货
    src: str  # 起点导航节点 ID
    dst: str  # 终点导航节点 ID
    heading: float  # 起始车头朝向
    end_heading: float  # 结束车头朝向
    start: int  # 动作开始时刻
    end: int | float  # 动作结束时刻，inf 表示持续占位
    job: str | None = None  # 所属订单 ID
    dock: str | None = None  # 离站期间仍占用的卸货工位 ID
    standby: str | None = None  # 回泊目标点 ID
    timing: tuple = ()  # 行驶速度变化处的（累计时间比例，累计弧长比例）
    tracking_bound_rad: float | None = None  # 车辆预报的沿路车身最大偏角
    bin_name: str | None = None  # 订单指定的装卸货位，同一节点可对应多个货位

    def shift(self, ms):
        return replace(self, start=self.start + ms, end=self.end + ms)

    def fraction_at(self, at):
        return interpolate((at - self.start) / (self.end - self.start), self.timing)[0]

    def offset_at(self, distance_fraction):
        time, _ = interpolate(distance_fraction, self.timing, inverse=True)
        return time * (self.end - self.start)

    @property
    def resource(self):
        if self.kind == "drive":
            return f"edge:{self.src}>{self.dst}"
        if self.kind in {"pickup", "dropoff"}:
            return f"station:{self.src}"
        return f"node:{self.src}"


@dataclass(frozen=True, slots=True)
class GoalPose:
    arrival_heading: float  # 车辆停止平移时的朝向
    final_heading: float  # 进行装卸或待命时的朝向
    turn_ms: int | float  # 到位后还需占用节点的转向时间，inf 表示不可行

    def turns(self, node, start, job, *, standby=None):
        if not self.turn_ms:
            return ()
        return (
            Action("turn", node, node, self.arrival_heading, self.final_heading,
                   start, start + self.turn_ms, job, standby=standby),
        )


@dataclass(frozen=True)
class VehicleMotion:
    """Predict high-level actions and occupancy bounds for a simulated forklift."""

    speeds: DriveSpeeds = DEFAULT_SPEEDS
    heading_tolerance_deg: float = 2.0

    def __post_init__(self):
        if not 0 <= self.heading_tolerance_deg < 90:
            raise ValueError("车辆行驶衔接的航向容差须为 [0, 90) 度")

    def for_vehicle(self, row):
        settings = row.get("motion", {})
        model = settings if isinstance(settings, VehicleMotion) else replace(self, **settings)
        if "speedsMps" in row:
            model = replace(model, speeds=replace(model.speeds, **row["speedsMps"]))
        return model

    @property
    def tracking_bound_rad(self):
        return math.radians(self.heading_tolerance_deg)

    def can_track(self, heading, target, distance):
        bound = self.tracking_bound_rad if distance > 0 else 0.0
        return abs(angle(heading, target)) <= bound + ANGLE_EPS

    def pivot_ms(self, heading, target, turn_allowed, distance):
        if self.can_track(heading, target, distance):
            return 0
        return turn_ms(heading, target) if turn_allowed else math.inf

    def entry_ms(self, edge, heading, turn_allowed):
        # A zero-length connector cannot change body heading during traversal.
        if not edge.length and abs(angle(edge.entry, edge.exit)) > ANGLE_EPS:
            return math.inf
        return self.pivot_ms(heading, edge.entry, turn_allowed, edge.length)

    def travel_profile(self, edge, loaded):
        return edge.travel_profile(loaded, self.speeds)

    def travel_ms(self, edge, heading, loaded, turn_allowed):
        duration, _ = self.travel_profile(edge, loaded)
        return self.entry_ms(edge, heading, turn_allowed) + duration

    def goal_pose(self, heading, target, turn_allowed, approach_distance=0.0):
        if target is None:
            return GoalPose(heading, heading, 0)
        duration = self.pivot_ms(heading, target, turn_allowed, approach_distance)
        if duration:
            return GoalPose(heading, target, duration)
        stopped_heading = target if approach_distance > 0 else heading
        return GoalPose(stopped_heading, stopped_heading, 0)

    def traverse(self, edge, heading, loaded, start, job, *, entry_turn_allowed, arrival):
        turn = self.entry_ms(edge, heading, entry_turn_allowed)
        if not (math.isfinite(turn) and math.isfinite(arrival.turn_ms)):
            return ()
        steps = []
        if turn:
            steps.append(Action("turn", edge.src, edge.src, heading, edge.entry, start, start + turn, job))
            start += turn
            heading = edge.entry
        duration, timing = self.travel_profile(edge, loaded)
        end = start + duration
        steps.append(
            Action("drive", edge.src, edge.dst, heading, arrival.arrival_heading, start, end, job,
                   timing=timing, tracking_bound_rad=self.tracking_bound_rad if edge.length else 0.0)
        )
        return (*steps, *arrival.turns(edge.dst, end, job))


DEFAULT_MOTION = VehicleMotion()
