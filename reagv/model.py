from dataclasses import dataclass, field
from math import inf
from typing import TYPE_CHECKING

from .motion import DEFAULT_MOTION, Action, VehicleMotion

if TYPE_CHECKING:
    from .warehouse import DeadEndAisle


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
    pickup_bin: str | None = None
    dropoff_bin: str | None = None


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
    motion: VehicleMotion = DEFAULT_MOTION
    bypassed: dict[str, tuple[Action, ...]] = field(default_factory=dict)  # 当前目标下因车辆占用而绕开的出边
    aisles: set["DeadEndAisle"] = field(default_factory=set)  # 车辆尚未完全退出的单口巷道

    @property
    def speeds(self):
        return self.motion.speeds

    @property
    def block(self):
        return self.job.block if self.job else self.standby_reason

    @property
    def routing_goal(self):
        """Derive (destination, loaded leg, onward destination) from the active job."""
        if self.job is None:
            return self.standby_node, False, None
        if self.job.picked is None:
            return self.job.pickup, False, self.job.dropoff
        return self.job.dropoff, True, None

    def pose(self, at):
        if self.plan:
            step = self.plan[0]
            if step.kind == "drive" and step.start <= at < step.end:
                return {
                    "edge": step.resource,
                    "from": step.src,
                    "to": step.dst,
                    "fraction": round(step.fraction_at(at), 4),
                }
        return {"node": self.node}
