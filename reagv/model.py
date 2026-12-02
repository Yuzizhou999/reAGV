from dataclasses import dataclass, field, replace
from math import inf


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

    def shift(self, ms):
        return replace(self, start=self.start + ms, end=self.end + ms)

    @property
    def resource(self):
        if self.kind == "drive":
            return f"edge:{self.src}>{self.dst}"
        if self.kind in {"pickup", "dropoff"}:
            return f"station:{self.src}"
        return f"node:{self.src}"


def park(node, heading, start, end=inf, job=None):
    return Action("wait", node, node, heading, heading, start, end, job)


@dataclass(frozen=True, slots=True)
class Block:
    reason: str  # 阻塞原因
    resource: str  # 涉及的路段、节点或工位标识
    owner: str | None = None  # 占用资源的车辆 ID
    until: int | None = None  # 冲突窗口结束时刻，未知时为空
    from_ms: int | None = None  # 冲突子段开始时刻


@dataclass
class Order:
    id: str  # 订单 ID
    pallet: str  # 托盘 ID
    pickup: str  # 取货工位节点 ID
    dropoff: str  # 放货工位节点 ID
    release: int  # 到单时刻
    pickup_ms: int = 5000  # 装货时长
    dropoff_ms: int = 5000  # 卸货时长
    vehicle: str | None = None  # 执行车辆 ID
    assigned: int | None = None  # 派车时刻
    picked: int | None = None  # 装货完成时刻
    delivered: int | None = None  # 卸货完成时刻
    cleared: int | None = None  # 车身完全离开放货工位的时刻
    block: Block | None = None  # 当前阻塞详情


@dataclass
class Vehicle:
    id: str  # 车辆 ID
    node: str  # 最近到达的导航节点
    heading: float  # 最近完成动作后的车头朝向
    job: Order | None = None  # 当前执行的订单对象
    plan: tuple[Action, ...] = ()  # 已下发且尚未完成的动作
    history: list[Action] = field(default_factory=list)  # 全部已下发动作
    commitments: list[tuple[int, int]] = field(default_factory=list)  # 每批的下发与结束时刻
    last_progress: int = 0  # 最近一次朝目标取得进展的时刻
    best_remaining: float = inf  # 当前目标下记录过的最小剩余用时
    recovering: bool = False  # 是否处于解堵状态
    standby_node: str | None = None  # 分配的待命点 ID
    standby_reason: Block | None = None  # 待命或回泊受阻详情
    visited: dict[str, int] = field(default_factory=dict)  # 当前目标下各节点的到访次数

    def pose(self, at):
        if self.plan:
            step = self.plan[0]
            if step.kind == "drive" and step.start <= at < step.end:
                return {
                    "edge": step.resource,
                    "from": step.src,
                    "to": step.dst,
                    "fraction": round((at - step.start) / (step.end - step.start), 4),
                }
        return {"node": self.node}
