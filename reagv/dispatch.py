"""Single-clock online dispatcher. Public operations are submit, close, advance and snapshot."""

from dataclasses import asdict
from math import inf, isfinite

from .model import Block, Order, Vehicle, park
from .pibt import PIBT
from .traffic import DEAD_END_OCCUPIED, ONCOMING_NO_TURN_LANE, Closure


class Dispatch:
    def __init__(
        self,
        road,
        vehicles,
        *,
        stop_cost_ms=2000,
        review_ms=5000,
        lookahead_ms=500,
        recovery_ms=20000,
    ):
        self.road = road
        self.cars = {}
        for row in vehicles:
            vid = row["vehicleId"]
            node = row["initialNodeId"].removeprefix("fork:")
            car = Vehicle(
                vid, node, row.get("initialHeadingRad", road.headings[node]),
                motion=road.default_motion.for_vehicle(row),
            )
            if node in road.aisle_at:
                car.aisles.add(road.aisle_at[node])
            if vid in self.cars or any(
                road.conflicts(park(node, car.heading, 0), park(v.node, v.heading, 0))
                for v in self.cars.values()
            ):
                raise ValueError(f"重复车辆或初始占位重叠: {vid}")
            self.cars[vid] = car
        self.starts = {v.id: (v.node, v.heading) for v in self.cars.values()}
        if not (review_ms > 0 and recovery_ms > 0 and stop_cost_ms >= 0 and lookahead_ms >= 0):
            raise ValueError("复查周期和解堵时限须为正数，停车代价和前瞻时间须非负")
        self.stop_cost_ms, self.review_ms = stop_cost_ms, review_ms
        self.lookahead_ms, self.recovery_ms = lookahead_ms, recovery_ms
        # now 是当前仿真时刻，due 是下一轮调度时刻。
        self.now, self.due = 0, 0
        self.orders, self.wait_reasons = {}, {}
        self.closures, self.events = [], []
        self.released = set()
        self.standby_states = {}

    # 提交订单
    def submit(self, row):
        # 将货位名和导航点 ID 统一解析为地图中的装卸工位。
        def endpoint(role):
            node = row.get(role + "NodeId")
            name = row.get(role + "Bin")
            station = self.road.station(name if name is not None else node, role)
            if name is not None and node is not None and self.road.station(node, role) != station:
                raise ValueError(f"货位与导航点不一致: {name}, {node}")
            return station

        job = Order(
            row["taskId"],
            row["payloadId"],
            endpoint("pickup"),
            endpoint("dropoff"),
            row.get("releaseTimeMs", self.now),
            row.get("pickupServiceMs", 5000),
            row.get("dropoffServiceMs", 5000),
            pickup_bin=row.get("pickupBin"),
            dropoff_bin=row.get("dropoffBin"),
        )
        if job.id in self.orders:
            raise ValueError(f"重复任务: {job.id}")
        if any(t.pallet == job.pallet and t.delivered is None for t in self.orders.values()):
            raise ValueError(f"托盘已有搬运任务: {job.pallet}")
        if min(job.pickup_ms, job.dropoff_ms) <= 0 or job.release < 0:
            raise ValueError("装卸时长须为正数，到单时间须非负")
        self.orders[job.id] = job
        # 新单可能让下次调度提前，已到达的订单从当前时刻处理。
        self.due = min(self.due, max(self.now, job.release))
        return job

    # 关闭资源
    def close(self, resource, start_ms, end_ms, reason="temporarily_closed"):
        """Admit a closure after already confirmed overlapping commands have cleared."""
        kind, name = resource.split(":", 1)
        exists = (
            (kind == "edge" and tuple(name.split(">")) in self.road.edges)
            or (kind == "node" and name in self.road.points)
            or (kind == "station" and name in self.road.stations)
        )
        if not exists or start_ms < self.now or end_ms <= start_ms:
            raise ValueError(f"无效的资源关闭区间: {resource} [{start_ms}, {end_ms})")
        c = Closure(resource, start_ms, end_ms, reason)
        start = max(
            [start_ms]
            + [
                s.end
                for v in self.cars.values()
                for s in v.plan
                if c.affects(s) and s.start < end_ms and start_ms < s.end
            ]
        )
        if start >= end_ms:
            raise ValueError(f"已承诺的动作占用了全部关闭时段: {resource}")
        self.closures.append(Closure(resource, start, end_ms, reason))
        self.due = min(self.due, start)
        return start

    def log(self, kind, job=None, vid=None, **detail):
        self.events.append(
            dict(timeMs=self.now, kind=kind, task=job.id if job else None, vehicle=vid, **detail)
        )

    def _block(self, job, reason):
        if job.block != reason:
            self.log(
                "blocked" if reason else "resumed",
                job,
                job.vehicle,
                reason=asdict(reason) if reason else None,
                palletLocation=self.pallet_location(job),
            )
            job.block = reason

    # 分配订单
    def _assign(self):
        free = sorted(
            (v for v in self.cars.values() if not v.job and not v.plan), key=lambda v: v.id
        )
        pending = [t for t in self.orders.values() if t.id in self.released and t.vehicle is None]
        if not free or not pending:
            return
        # 掩码表示已经用掉的车辆，每个掩码保存对应的最低成本和派单组合。
        matches = {0: (0, ())}
        for job in pending:
            # 估计空驶、载货和装卸总时间，扣掉等待时长以照顾较早到达的订单。
            costs = [
                self.road.transport_time(v.node, v.heading, job.pickup, job.dropoff, motion=v.motion)
                + job.pickup_ms
                + job.dropoff_ms
                - (self.now - job.release)
                for v in free
            ]
            if all(not isfinite(c) for c in costs):
                self._block(job, Block("no_directed_route", "station:" + job.pickup))
                continue
            if job.block:
                self._block(job, None)
            # 从处理本单之前的匹配快照扩展，保证一张单只派给一辆车。
            for mask, (total, pairs) in list(matches.items()):
                for i, cost in enumerate(costs):
                    bit = 1 << i
                    if mask & bit or not isfinite(cost):
                        continue
                    new = mask | bit
                    if new not in matches or total + cost < matches[new][0]:
                        matches[new] = total + cost, pairs + ((i, job),)
        # 先最大化派单数量，再比较总成本。
        best = min(matches, key=lambda mask: (-mask.bit_count(), matches[mask][0]))
        for i, job in matches[best][1]:
            car = free[i]
            car.job, car.standby_node, car.standby_reason = job, None, None
            self._start_goal(car, job.pickup)
            job.vehicle, job.assigned = car.id, self.now
            self.log("assigned", job, car.id)

    def _start_goal(self, car, goal):
        car.last_progress, car.recovering = self.now, False
        car.best_remaining = self.road.trip_time(car.node, car.heading, goal, False, motion=car.motion)
        car.visited = {car.node: 1}
        car.bypassed.clear()

    def _record_progress(self, car, goal, loaded):
        # 只有剩余时间低于当前目标的历史最小值，才刷新进度时刻。
        cost = self.road.trip_time(car.node, car.heading, goal, loaded, motion=car.motion)
        if cost < car.best_remaining:
            car.best_remaining, car.last_progress, car.recovering = cost, self.now, False
        car.visited[car.node] = car.visited.get(car.node, 0) + 1

    def needs_standby(self, car):
        goal = car.standby_node
        return goal is not None and (
            car.node != goal or self.road.goal_alignment_ms(goal, car.heading, motion=car.motion) != 0
        )

    def _assign_standby(self):
        points = self.road.standby_points
        if not points:
            return
        # 已到单的放货位保留到车辆离站，取货位保留到装货结束。
        working = set()
        for t in self.orders.values():
            if t.id in self.released and t.cleared is None:
                working.add(t.dropoff)
                if t.picked is None:
                    working.add(t.pickup)
        closed = {
            name
            for c in self.closures
            if c.start <= self.now < c.end
            for kind, name in (c.resource.split(":", 1),)
            if kind in ("node", "station")
        }
        for car in self.cars.values():
            if not car.plan and (
                car.standby_node in working
                or (car.standby_node in closed and car.node != car.standby_node)
            ):
                car.standby_node = None
        available = points.keys() - working - closed - {v.standby_node for v in self.cars.values()}
        for car in sorted(self.cars.values(), key=lambda v: v.id):
            if car.job or car.plan or car.standby_node:
                continue
            # 先选可达的停车点，充电点作为后备，同类按空驶时间排序。
            reachable = (
                (points[n] == "charge", cost, n)
                for n in available
                if isfinite(cost := self.road.trip_time(
                    car.node, car.heading, n, False, motion=car.motion
                ))
            )
            choice = min(reachable, default=None)
            if choice:
                _, _, goal = choice
                car.standby_node = goal
                car.standby_reason = None
                self._start_goal(car, goal)
                available.remove(goal)

    def _report_standby(self, car, blocked):
        if car.job:
            status = None
        elif car.plan:
            status = "returning" if car.plan[0].standby else "yielding"
        elif car.standby_node is None:
            status = "waiting_for_standby"
            blocked = Block("no_standby_point", "")
        elif self.needs_standby(car):
            status = "return_blocked"
        else:
            status = "parked"
        car.standby_reason = blocked
        state = {
            "standbyStatus": status,
            "standbyNode": car.standby_node,
            "standbyReason": asdict(blocked) if blocked else None,
        }
        if state != self.standby_states.get(car.id):
            self.standby_states[car.id] = state
            self.log("standby", vid=car.id, **state)

    def _finish(self, car):
        while car.plan and car.plan[0].end == self.now:
            s, car.plan = car.plan[0], car.plan[1:]
            car.node, car.heading = s.dst, s.end_heading
            aisle = self.road.aisle_at.get(car.node)
            pose = park(car.node, car.heading, self.now)
            car.aisles = {a for a in car.aisles if a == aisle or self.road.blocks_aisle_mouth(a, pose)}
            if aisle is not None:
                car.aisles.add(aisle)
            job = car.job
            if s.kind == "pickup":
                job.picked, car.last_progress = self.now, self.now
                car.visited, car.best_remaining, car.recovering = {}, inf, False
                car.bypassed.clear()
                self.log("picked", job, car.id, node=car.node)
            elif s.kind == "dropoff":
                job.delivered = self.now
                self.log("delivered", job, car.id, node=car.node)
            elif s.kind == "drive":
                if job and job.delivered is not None:
                    # 离开工位后释放订单。后续已承诺的出巷路线结束才能重新派车。
                    if not car.plan or car.plan[0].dock != s.dock:
                        job.cleared, car.job = self.now, None
                        self.log("cleared", job, car.id, node=car.node)
                elif job:
                    goal = job.dropoff if job.picked is not None else job.pickup
                    self._record_progress(car, goal, job.picked is not None)
                elif car.standby_node:
                    self._record_progress(car, car.standby_node, False)

    @staticmethod
    def was_moving(car, at):
        return bool(car.history and car.history[-1].end == at and car.history[-1].kind == "drive")

    def _next_event(self):
        events = [t.release for t in self.orders.values() if t.release > self.now]
        events.extend(time for c in self.closures for time in (c.start, c.end) if time > self.now)
        for v in self.cars.values():
            if v.plan:
                events.append(v.plan[0].end)
                # 提前计算计划末尾之后的动作，让相邻行驶段可直接衔接。
                prefetch = v.plan[-1].end - self.lookahead_ms
                if prefetch > self.now:
                    events.append(prefetch)
        if any(t.id in self.released and t.cleared is None for t in self.orders.values()) or any(
            self.needs_standby(v) for v in self.cars.values()
        ):
            events.append((self.now // self.review_ms + 1) * self.review_ms)
        return min(events, default=inf)

    def _waiting_cycle_vehicles(self, blocked):
        # 只沿释放时间未知的阻塞关系追踪，取链中首尾相接的车辆。
        waits = {
            vid: b.owner for vid, b in blocked.items() if b.until is None and b.owner in blocked
        }
        cyclic = set()
        for root in waits:
            vid = root
            chain = {}
            while vid in waits and vid not in chain:
                chain[vid] = len(chain)
                vid = waits[vid]
            if vid in chain:
                cyclic.update(list(chain)[chain[vid] :])
        return {vid for vid in cyclic if not self.cars[vid].recovering}

    def _cycle(self):
        # 先结算已结束的动作并释放到单，再让空车优先接单。
        for car in self.cars.values():
            self._finish(car)
        for t in self.orders.values():
            if t.release <= self.now and t.id not in self.released:
                self.released.add(t.id)
                self.log("released", t)
        self._assign()
        self._assign_standby()
        # 长时间无进展且有车辆阻挡或重复到访时，允许扩大绕行范围。
        for v in self.cars.values():
            job = v.job
            blocker = v.block
            if (
                (job.delivered is None if job else self.needs_standby(v))
                and not v.recovering
                and (blocker is None or blocker.reason not in {DEAD_END_OCCUPIED, ONCOMING_NO_TURN_LANE})
                and self.now - v.last_progress >= self.recovery_ms
                and ((blocker and blocker.owner) or any(n > 1 for n in v.visited.values()))
            ):
                v.recovering = True
                self.log(
                    "recovery",
                    job,
                    v.id,
                    reason="no_goal_progress",
                    lastProgressMs=v.last_progress,
                    node=v.node,
                    blocker=asdict(blocker) if blocker else None,
                )
        planner = PIBT(self, self._next_event())
        chosen, blocked = planner.decide()
        escaping = self._waiting_cycle_vehicles(blocked)
        if escaping:
            # 从本轮初始占用重新规划，对互等的车辆放宽绕行成本限制。
            alternate, remaining = planner.decide(escaping)
            for vid in sorted(escaping & alternate.keys()):
                car = self.cars[vid]
                self.log(
                    "recovery",
                    car.job,
                    vid,
                    reason="wait_cycle",
                    node=car.node,
                    blocker=asdict(blocked[vid]),
                )
            chosen, blocked = alternate, remaining
        # 最终决策统一下发，前瞻动作追加到车辆已承诺的计划末尾。
        for vid, decision in chosen.items():
            car = self.cars[vid]
            car.plan += decision.steps
            car.bypassed = decision.bypassed
            car.history.extend(decision.steps)
            car.commitments.append((self.now, decision.steps[-1].end))
            if decision.steps[0].kind == "wait":
                self.wait_reasons[vid, decision.steps[0].start] = decision.cause
            if decision.yielding_to:
                self.log(
                    "yield",
                    car.job,
                    vid,
                    forVehicle=decision.yielding_to,
                    destination=decision.steps[-1].dst,
                )
        for vid, car in self.cars.items():
            if car.job:
                reason = blocked.get(vid)
                if car.plan and car.plan[0].kind == "wait":
                    reason = self.wait_reasons[vid, car.plan[0].start]
                self._block(car.job, reason)
            if self.road.standby_points:
                self._report_standby(car, None if car.job else blocked.get(vid))
        self.due = self._next_event()

    def advance(self, until_ms):
        if until_ms < self.now:
            raise ValueError("仿真时钟不能回退")
        # 逐个跳到事件的发生时刻，处理截至 until_ms 的全部事件。
        while self.due <= until_ms:
            self.now = self.due
            self._cycle()
        self.now = until_ms

    def pallet_location(self, t):
        if t.delivered is not None:
            return {"node": t.dropoff}
        if t.picked is None:
            return {"node": t.pickup}
        return {"vehicle": t.vehicle, **self.cars[t.vehicle].pose(self.now)}

    def snapshot(self):
        tasks = []
        for t in self.orders.values():
            if t.id not in self.released:
                continue
            status = (
                "completed"
                if t.delivered is not None
                else "blocked"
                if t.block
                else "in_progress"
                if t.vehicle
                else "pending"
            )
            tasks.append(
                {
                    "taskId": t.id,
                    "payloadId": t.pallet,
                    "pickupNodeId": t.pickup,
                    "dropoffNodeId": t.dropoff,
                    "pickupBin": t.pickup_bin,
                    "dropoffBin": t.dropoff_bin,
                    "status": status,
                    "vehicle": t.vehicle,
                    "reason": asdict(t.block) if t.block else None,
                    "payloadAt": self.pallet_location(t),
                    "releaseMs": t.release,
                    "assignedMs": t.assigned,
                    "pickedMs": t.picked,
                    "deliveredMs": t.delivered,
                    "clearedMs": t.cleared,
                }
            )
        vehicles = {
            v.id: {
                **v.pose(self.now),
                "activity": v.plan[0].kind if v.plan else ("waiting" if v.job else "idle"),
                "task": v.job.id if v.job else None,
                **self.standby_states.get(v.id, {}),
            }
            for v in self.cars.values()
        }
        return {"timeMs": self.now, "vehicles": vehicles, "tasks": tasks}
