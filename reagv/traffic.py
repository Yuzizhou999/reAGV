"""Continuous-time reservations for the four active vehicles."""

from dataclasses import dataclass
from math import inf

from .model import Block, park

DEAD_END_OCCUPIED = "dead_end_occupied"
ONCOMING_NO_TURN_LANE = "oncoming_no_turn_lane"


@dataclass(frozen=True)
class Closure:
    resource: str
    start: int
    end: int
    reason: str

    def affects(self, action):
        if action.kind == "wait":
            return False
        return (
            self.resource in {action.resource, "node:" + action.dst}
            or (action.dock is not None and self.resource == "station:" + action.dock)
            or (action.standby == action.dst and self.resource == "station:" + action.dst)
        )


def occupancy(car, steps):
    # 已承诺动作结束后，车辆继续占据末端位置，直到安排后续动作。
    if steps:
        last = steps[-1]
        return (*steps, park(last.dst, last.end_heading, last.end))
    return (park(car.node, car.heading, 0),)


def closure_delay(actions, closures):
    delay = 0
    for c in closures:
        for s in actions:
            if c.affects(s) and s.start < c.end and c.start < s.end:
                delay = max(delay, c.end - s.start)
    return delay

# 在保留所有其他车辆已承诺占用（时空资源）的前提下，最早的出发时间
def fit(road, vid, actions, paths, closures):
    first, last = actions[0], actions[-1]
    ready = first.start
    tail = park(last.dst, last.end_heading, last.end)
    # 先收集可能冲突的占用窗口和关闭区间，再计算整组动作需要推迟多久。
    constraints = []
    for vid2, path in paths.items():
        if vid2 == vid:
            continue
        for other in path:
            if other.end <= ready:
                continue
            for action in (*actions, tail):
                if action.start >= other.end:
                    continue
                for a0, a1, b0, b1 in road.conflict_windows(action, other):
                    if a0 >= b1:
                        continue
                    reason = Block(
                        "vehicle_occupancy",
                        other.resource,
                        vid2,
                        None if b1 == inf else b1,
                        b0 if (b0, b1) != (other.start, other.end) else None,
                    )
                    constraints.append((a0, a1, b0, b1, reason))
    for closure in closures:
        for action in actions:
            if action.start < closure.end and closure.affects(action):
                constraints.append(
                    (
                        action.start,
                        action.end,
                        closure.start,
                        closure.end,
                        Block(closure.reason, closure.resource, until=closure.end),
                    )
                )

    delay, cause = 0, None
    while True:
        next_delay = delay
        for start, end, left, right, reason in constraints:
            # 半开区间边界相接时可连续通行，推迟后要重新检查其余窗口。
            if start + delay < right and left < end + delay:
                if right == inf:
                    return (), reason
                shift = right - start
                if shift > next_delay:
                    next_delay, cause = shift, reason
        if next_delay == delay:
            break
        delay = next_delay
    if delay == 0:
        return actions, None
    # 推迟出发时，车辆留在起点，等待期间的车身也需要通过占用检查。
    wait = park(first.src, first.heading, ready, ready + delay, first.job)
    for peer, path in paths.items():
        if peer == vid:
            continue
        for s in path:
            if s.start < wait.end and wait.start < s.end:
                for a0, a1, b0, b1 in road.conflict_windows(wait, s):
                    if a0 < b1 and b0 < a1:
                        return (), Block(
                            "waiting_space_occupied",
                            s.resource,
                            peer,
                            None if b1 == inf else b1,
                            b0 if (b0, b1) != (s.start, s.end) else None,
                        )
    return (wait, *(a.shift(delay) for a in actions)), cause
