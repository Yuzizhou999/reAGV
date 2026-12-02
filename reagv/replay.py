"""Audit executed actions independently of PIBT's reservation decisions."""

from collections import defaultdict
from dataclasses import replace
from itertools import combinations

from .model import park


def replay(sim):
    elapsed, lengths = defaultdict(int), 0.0
    standby_length = 0.0
    timelines, stops = {}, []
    picked, delivered, cleared = {}, {}, {}
    first_action = {}
    for vid, car in sim.cars.items():
        node, heading = sim.starts[vid]
        timeline, cursor = [], 0
        cargo = leaving = dock_pose = None
        for s in car.history:
            # 只回放截至当前时刻已执行的部分，动作间空档也算停车占位。
            if s.start >= sim.now:
                break
            if s.src != node or s.start < cursor:
                raise ValueError(f"{vid}: 不连续的动作 {s}")
            if cursor < s.start:
                timeline.append(park(node, heading, cursor, s.start))
            end = min(sim.now, s.end)
            timeline.append(s)
            if (cargo or leaving) and s.job != (cargo or leaving):
                raise ValueError(f"{vid}: 前一单尚未完成取送或离站")
            if s.standby and (s.job or s.standby not in sim.road.standby_points):
                raise ValueError(f"{vid}: 回泊动作的目标不合法: {s.standby}")
            if s.kind != "wait" and s.job:
                first_action.setdefault(s.job, s.start)
                job = sim.orders[s.job]
                if (
                    job.vehicle != vid
                    or job.assigned is None
                    or not job.release <= job.assigned <= s.start
                ):
                    raise ValueError(f"{s.job}: 动作与到单、派车记录不符")
            if s.kind == "drive":
                edge = sim.road.edges[s.src, s.dst]
                traveled = edge.length * (end - s.start) / (s.end - s.start)
                lengths += traveled
                if s.standby:
                    standby_length += traveled
            if end == s.end:
                if s.kind == "pickup":
                    if cargo or leaving or s.src != job.pickup or job.id in picked:
                        raise ValueError(f"{vid}: 取货顺序或工位错误")
                    cargo = job.id
                    picked[cargo] = end
                elif s.kind == "dropoff":
                    if cargo != s.job or s.src != job.dropoff:
                        raise ValueError(f"{vid}: 卸货顺序或工位错误")
                    delivered[cargo] = end
                    leaving, cargo = cargo, None
                    dock_pose = park(s.src, s.heading, end)
                elif s.kind == "drive" and leaving:
                    if s.dock != sim.orders[leaving].dropoff:
                        raise ValueError(f"{vid}: 卸货后未驶离对应工位")
                    # 根据实际到达姿态重新判断何时完全离开工位。
                    if not sim.road.conflicts(dock_pose, park(s.dst, s.end_heading, end)):
                        cleared[leaving], leaving = end, None
                node, heading = s.dst, s.end_heading
            cursor = end
        if cursor < sim.now:
            timeline.append(park(node, heading, cursor, sim.now))
        timelines[vid] = timeline

        pauses = []
        for s in timeline:
            end = min(s.end, sim.now)
            elapsed[s.kind] += end - s.start
            if s.kind == "wait":
                s = replace(s, end=end)
                # 连续停着的动作片段合并为一次停车。
                if pauses and pauses[-1].end == s.start:
                    pauses[-1] = replace(pauses[-1], end=s.end)
                else:
                    pauses.append(s)
        for t in sim.orders.values():
            if t.vehicle != vid:
                continue
            for s in pauses:
                left = max(s.start, t.assigned)
                right = min(s.end, t.cleared if t.cleared is not None else sim.now)
                if left < right:
                    stops.append(
                        {
                            "vehicle": vid,
                            "task": t.id,
                            "node": s.src,
                            "startMs": left,
                            "endMs": right,
                            "beforeStart": right <= first_action.get(t.id, sim.now),
                        }
                    )

    for t in sim.orders.values():
        if (picked.get(t.id), delivered.get(t.id), cleared.get(t.id)) != (
            t.picked,
            t.delivered,
            t.cleared,
        ):
            raise ValueError(f"{t.id}: 回放与托盘状态不一致")
    # 双指针扫描每对车辆的时间线，只检查时间有交集的动作。
    for left, right in combinations(timelines, 2):
        a, b = timelines[left], timelines[right]
        i = j = 0
        while i < len(a) and j < len(b):
            x, y = a[i], b[j]
            if x.start < y.end and y.start < x.end:
                for a0, a1, b0, b1 in sim.road.conflict_windows(x, y):
                    if max(a0, b0) < min(a1, b1, sim.now):
                        raise ValueError(
                            f"{max(a0, b0)} ms: {left} {x.resource} 与 {right} {y.resource} 冲突"
                        )
            if x.end <= y.end:
                i += 1
            if y.end <= x.end:
                j += 1
    for path in timelines.values():
        for s in path:
            for c in sim.closures:
                if c.affects(s) and s.start < c.end and c.start < min(s.end, sim.now):
                    raise ValueError(f"{s.start} ms: 动作占用了已关闭资源 {c.resource}")

    underway = [s for s in stops if not s["beforeStart"]]
    waiting = sum(s["endMs"] - s["startMs"] for s in underway)
    prestart = sum(s["endMs"] - s["startMs"] for s in stops if s["beforeStart"])
    parked = sum(e["standbyStatus"] == "parked" for e in sim.standby_states.values())
    return {
        "released": len(sim.released),
        "completed": len(delivered),
        "cleared": len(cleared),
        "lastClearMs": max(cleared.values(), default=None),
        "parkedVehicles": parked,
        "travelM": round(lengths, 3),
        "standbyTravelM": round(standby_length, 3),
        "stopCount": len(underway),
        "travelWaitMs": waiting,
        "beforeStartWaitMs": prestart,
        "idleMs": elapsed["wait"] - waiting - prestart,
        "serviceMs": elapsed["pickup"] + elapsed["dropoff"],
        "rotationMs": elapsed["turn"],
        "driveMs": elapsed["drive"],
        "resourceOverlaps": 0,
    }, stops
