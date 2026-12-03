"""Priority inheritance with transactional backtracking over short motion commands."""

from dataclasses import dataclass, replace
from math import ceil, inf

from .model import Action, Block, park
from .speed import interpolate
from .traffic import DEAD_END_OCCUPIED, ONCOMING_NO_TURN_LANE, closure_delay, fit, occupancy
from .warehouse import bezier


@dataclass(frozen=True)
class Decision:
    steps: tuple
    cause: Block | None
    yielding_to: str | None
    bypassed: dict[str, tuple[Action, ...]]


class PIBT:
    def __init__(self, sim, next_review):
        self.sim = sim
        self.road = sim.road
        self.now, self.next_review = sim.now, next_review
        self.paths = {vid: occupancy(v, v.plan) for vid, v in sim.cars.items()}
        self.blocking_peers = {
            block.owner for car in sim.cars.values()
            if (block := car.block) and block.owner
        }
        self.escape = ()

    def eligible(self, car):
        if not car.plan:
            return True
        # 搬运车的行驶或转向接近结束时，可以从计划末尾预排下一步。
        return (
            car.job is not None
            and car.job.delivered is None # 有任务且未送达
            and car.plan[-1].end <= self.now + self.sim.lookahead_ms # 计划最后动作在 now + lookahead_ms 内结束
            and all(s.kind in {"drive", "turn"} for s in car.plan) # 计划里只有 drive 和 turn
        )

    def options(self, car, node, heading, ready, inherited, *, allow_retrace=False, max_extra_ms=inf,
                avoid=frozenset()):
        job = car.job
        if job is None and car.aisles:
            goal = None if inherited else car.standby_node
            choices = []
            for steps in self.idle_aisle_departures(car, node, heading, ready):
                last = steps[-1]
                cost = last.end - ready
                if goal is not None:
                    cost += self.road.trip_time(last.dst, last.end_heading, goal, False, motion=car.motion)
                    steps = tuple(replace(step, standby=goal) for step in steps)
                if cost < inf:
                    choices.append((cost, steps))
            return choices, None if choices else Block("no_aisle_exit", "node:" + node)
        # 没任务且被别的车请求让行
        if job is None and inherited:
            # 空车被请求让行时，可以尝试任意出边，回泊目标暂时让位。
            return [
                (steps[-1].end - ready, steps)
                for e in self.road.outgoing[node]
                if (steps := self.road.move(e, heading, False, False, ready, None, motion=car.motion))
            ], None
        loaded = job is not None and job.picked is not None
        goal = (job.dropoff if loaded else job.pickup) if job else car.standby_node
        job_id = job.id if job else None
        onward = job.dropoff if job and not loaded else None
        # 已到目标点
        if self.road.can_finish(node, heading, goal, onward, motion=car.motion):
            pose = self.road.goal_pose(node, heading, motion=car.motion)
            aligned = ready + pose.turn_ms
            target_heading = pose.final_heading
            prefix = pose.turns(node, ready, job_id, standby=None if job else goal)
            # 无任务，停在回泊点
            if job is None:
                return [(aligned - ready, prefix)], None
            # 有任务，装载服务
            kind = "dropoff" if loaded else "pickup"
            end = aligned + (job.dropoff_ms if loaded else job.pickup_ms)
            service = (
                *prefix,
                Action(kind, node, node, target_heading, target_heading, aligned, end, job.id,
                       bin_name=job.dropoff_bin if loaded else job.pickup_bin),
            )
            if not loaded:
                return [(end - ready, service)], None
            # 单口巷道内按整车出巷的用时比较候选，并一起预订卸货和出巷。
            aisle = self.road.aisle_at.get(node)
            if aisle is None:
                departures = self.road.departures(node, target_heading, end, job.id, motion=car.motion)
            else:
                departures = self.road.aisle_departures(aisle, node, target_heading, end, job.id, motion=car.motion)
            choices = [
                (exit_steps[-1].end - ready, service + exit_steps)
                for exit_steps in departures
            ]
            return choices, None if choices else Block("no_station_exit", "station:" + node)

        closed = frozenset(
            c.resource
            for c in self.sim.closures
            if c.start <= ready < c.end and not c.resource.startswith("station:")
        )
        route_args = dict(motion=car.motion, onward=onward, allow_retrace=inherited or allow_retrace,
                          max_extra_ms=max_extra_ms)
        routes = self.road.routes(node, heading, goal, loaded, closed | avoid, **route_args)
        if avoid and not routes:
            routes = self.road.routes(node, heading, goal, loaded, closed, **route_args)
        if closed:
            # 保留眼前暂时关闭的候选边，让短等放行也能参与绕行比较。
            routes += [
                (cost, e)
                for cost, e in self.road.routes(node, heading, goal, loaded, **route_args)
                if f"edge:{node}>{e.dst}" in closed or f"node:{e.dst}" in closed
            ]
        if not routes:
            # 沿正常通行时的路线寻找导致目标不可达的关闭资源。
            here, direction = node, heading
            while not self.road.can_finish(here, direction, goal, onward, motion=car.motion):
                normal = self.road.routes(here, direction, goal, loaded, motion=car.motion,
                                          onward=onward, allow_retrace=True)
                if not normal:
                    break
                edge = normal[0][1]
                for c in self.sim.closures:
                    if (
                        c.resource in {f"edge:{here}>{edge.dst}", f"node:{edge.dst}"}
                        and c.start <= ready < c.end
                    ):
                        return [], Block(c.reason, c.resource, until=c.end)
                if self.road.can_finish(edge.dst, edge.exit, goal, onward, motion=car.motion, arriving=edge):
                    break
                here, direction = edge.dst, edge.exit
            return [], Block("no_directed_route", "node:" + goal)
        choices = []
        for cost, e in routes:
            terminal = self.road.can_finish(e.dst, e.exit, goal, onward, motion=car.motion, arriving=e)
            steps = self.road.move(e, heading, loaded, terminal, ready, job_id, motion=car.motion)
            if not job:
                steps = tuple(replace(s, standby=goal) for s in steps)
            choices.append((cost, steps))
        return choices, None

    def still_blocked(self, car, ready, paths):
        """Recheck the actual reservations that previously made a detour worthwhile."""
        active = {}
        for resource, approach in car.bypassed.items():
            offset = ready - approach[0].start
            steps = tuple(s.shift(offset) for s in approach)
            scheduled, _ = fit(self.road, car.id, steps, paths, self.sim.closures)
            if not scheduled or scheduled[0].kind == "wait":
                active[resource] = approach
        return active

    def pace(self, vid, actions, paths):
        """Match a slower vehicle a few metres ahead on the same line of travel."""
        move = next((s for s in actions if s.kind == "drive"), None)
        if move is None or any(s.kind not in ("drive", "turn") for s in actions):
            return actions, 0
        edge = self.road.edges[move.src, move.dst]
        origin, *_, end = edge.controls
        if origin == end:
            return actions, 0
        axis = (end - origin) / abs(end - origin)
        nominal = move.end - move.start
        duration = nominal
        for peer, path in paths.items():
            if peer == vid:
                continue
            lead = next(
                (s for s in path if s.kind == "drive" and s.start <= move.start < s.end), None
            )
            if lead is None:
                continue
            leading = self.road.edges[lead.src, lead.dst]
            aligned = (leading.controls[-1] - leading.controls[0]) / axis
            if aligned.real <= 0 or abs(aligned.imag) > 0.2 * aligned.real:
                continue
            # 将前车的位置投影到本车行进方向，判断它是否在同一通道前方。
            elapsed = (move.start - lead.start) / (lead.end - lead.start)
            fraction, slope = interpolate(elapsed, lead.timing)
            position = bezier(leading.controls, leading.parameter(fraction))
            relative = (position - origin) / axis
            if 0 < relative.real <= 7 and abs(relative.imag) < 0.45:
                _, initial_slope = interpolate(0, move.timing)
                leader_m_per_ms = leading.length * slope / (lead.end - lead.start)
                duration = max(duration, ceil(edge.length * initial_slope / leader_m_per_ms))
        extra = duration - nominal
        if not extra:
            return actions, 0
        return tuple(
            replace(s, end=s.end + extra)
            if s is move
            else s.shift(extra)
            if s.start >= move.end
            else s
            for s in actions
        ), extra

    def can_leave(self, stopped, obstacle, *, motion=None):
        for edge in self.road.outgoing[stopped.src]:
            steps = self.road.move(edge, stopped.heading, False, False, 0, None, motion=motion)
            if steps and not any(self.road.conflicts(step, obstacle) for step in steps):
                return True
        return False

    # 判死锁
    def aisle_lock(self, vid, actions, paths):
        """Reject a stopping pose that leaves neither neighbouring vehicle an exit."""
        last = actions[-1]
        if last.dst == self.sim.cars[vid].standby_node:
            return None
        target = park(last.dst, last.end_heading, last.end)
        for peer, path in paths.items():
            if peer == vid:
                continue
            obstacle = path[-1]
            if abs(self.road.points[target.src] - self.road.points[obstacle.src]) > 4:
                continue
            if not self.can_leave(target, obstacle, motion=self.sim.cars[vid].motion) and not self.can_leave(
                obstacle, target, motion=self.sim.cars[peer].motion
            ):
                return Block("would_lock_aisle", obstacle.resource, peer)
        return None

    def dead_end_lock(self, car, steps, paths):
        """Keep visits exclusive and wait for the current holder outside the mouth."""
        tail = steps[-1]
        pose = park(tail.dst, tail.end_heading, tail.end)
        current = paths[car.id][-1]
        aisle_at = self.road.aisle_at
        job = car.job
        goal = (job.pickup if job.picked is None else job.dropoff) if job else car.standby_node
        destination = aisle_at.get(goal)
        entering = {aisle_at[s.dst] for s in steps if s.dst in aisle_at} - car.aisles
        for vid, path in paths.items():
            if vid == car.id:
                continue
            reserved = self.sim.cars[vid].aisles | {aisle_at[s.dst] for s in path if s.dst in aisle_at}
            for aisle in sorted(reserved - car.aisles, key=lambda a: (a.mouth, a.nodes)):
                if aisle in entering:
                    return Block(DEAD_END_OCCUPIED, "node:" + aisle.mouth, vid)
                if (aisle == destination and self.road.blocks_aisle_mouth(aisle, pose)
                        and (tail.dst == aisle.mouth or not self.road.blocks_aisle_mouth(aisle, current))):
                    return Block(DEAD_END_OCCUPIED, "node:" + aisle.mouth, vid)
        return None

    def no_turn_lane_lock(self, vid, steps, paths):
        for entering in steps:
            lane = self.road.no_turn_lane_at.get(entering.dst)
            if entering.kind != "drive" or lane is None or entering.src in lane:
                continue
            direction = self.road.no_turn_direction(lane, entering)
            for peer, path in paths.items():
                if peer == vid:
                    continue
                for step in path:
                    if (step.end > entering.start and (step.src in lane or step.dst in lane)
                            and self.road.no_turn_direction(lane, step) != direction):
                        return Block(ONCOMING_NO_TURN_LANE, "node:" + entering.dst, peer)
        return None

    def route_is_clear(self, car, node, heading, ready, paths):
        """A recovered vehicle can resume its shortest route once the obstruction clears."""
        job = car.job
        loaded = job is not None and job.picked is not None
        goal = (job.dropoff if loaded else job.pickup) if job else car.standby_node
        onward = job.dropoff if job and not loaded else None
        route = []
        while not self.road.can_finish(node, heading, goal, onward, motion=car.motion):
            options = self.road.routes(node, heading, goal, loaded, motion=car.motion,
                                       onward=onward, allow_retrace=True)
            if not options:
                return False
            edge = options[0][1]
            terminal = self.road.can_finish(edge.dst, edge.exit, goal, onward, motion=car.motion, arriving=edge)
            steps = self.road.move(edge, heading, loaded, terminal, ready, None, motion=car.motion)
            route.extend(steps)
            node, heading, ready = edge.dst, steps[-1].end_heading, steps[-1].end
        if not route:
            return True
        feasible, _ = fit(self.road, car.id, route, paths, self.sim.closures)
        return bool(feasible and feasible[0].kind != "wait")

    # 递归谈让路 + 拍板
    def select(self, vid, paths, chosen, chain):
        car = self.sim.cars[vid]
        # 候选动作从已承诺计划的末尾接续，预排时 ready 可能晚于当前时刻。
        tail = self.paths[vid][-1]
        ready = max(self.now, tail.start)
        node, heading = tail.src, tail.heading
        inherited = bool(chain)
        returning = not inherited and car.job is None
        recovery = vid in self.escape or (
            car.recovering and (inherited or not self.route_is_clear(car, node, heading, ready, paths))
        )
        new_stop = self.sim.stop_cost_ms if self.sim.was_moving(car, ready) else 0
        wait_cost = max(1, self.next_review - self.now) + new_stop
        # 解堵中的车可能要连续退让数段，直到被它挡住的车辆能通过。
        clearing = inherited or vid in self.escape or (recovery and vid in self.blocking_peers)
        bypassed = {} if clearing else self.still_blocked(car, ready, paths)
        # 没有临时关闭时，可用相同的等待代价提前剪掉更慢的绕行候选。
        timed_closures = any(c.end > ready for c in self.sim.closures)
        max_extra_ms = inf if inherited or recovery or timed_closures else wait_cost
        options, reason = self.options(car, node, heading, ready, inherited,
                                       allow_retrace=clearing, max_extra_ms=max_extra_ms, avoid=frozenset(bypassed))
        if not options:
            return None, reason
        # 常规规划比较绕行与等到下一轮的成本，让行和解堵放宽上限。
        limit = (
            inf
            if inherited or recovery
            else min(cost + closure_delay(steps, self.sim.closures) for cost, steps in options)
            + wait_cost
        )
        best_key, best = (limit, inf, 1), None
        for estimate, actions in sorted(options, key=lambda item: (item[0], item[1][-1].dst)):
            target = actions[-1].dst
            resource = f"edge:{node}>{target}"
            if inherited and target == node:
                continue
            # 解堵时提高重复到访节点的代价，优先尝试新的可行绕行。
            if recovery and target != node:
                estimate += car.visited.get(target, 0) * self.sim.recovery_ms
            if estimate > best_key[0]:
                continue
            # 各候选从同一份占用开始，递归产生的让行只保留在当前试探分支。
            trial_paths, trial_choices = paths, chosen
            while True:
                paced, extra = (
                    self.pace(vid, actions, trial_paths) if not inherited else (actions, 0)
                )
                steps, cause = fit(self.road, vid, paced, trial_paths, self.sim.closures)
                if steps and (lock := self.dead_end_lock(car, steps, trial_paths)):
                    steps, cause = (), lock
                if steps and (lock := self.no_turn_lane_lock(vid, steps, trial_paths)):
                    steps, cause = (), lock
                if (
                    steps
                    and any(s.kind == "drive" for s in steps)
                    and (lock := self.aisle_lock(vid, steps, trial_paths))
                ):
                    steps, cause = (), lock
                if (not clearing and cause and cause.reason == "vehicle_occupancy"
                        and all(s.kind in {"drive", "turn"} for s in actions) and target != node):
                    bypassed[resource] = actions
                if steps:
                    delay = steps[0].end - ready if steps[0].kind == "wait" else 0
                    if cause is not None and reason is None:
                        reason = cause
                    if returning and delay:
                        # 等待回泊的空车保留可派单状态。
                        break
                    dock_clear = next((s.end for s in reversed(steps) if s.dock is not None), inf)
                    # 卸货本身就会停车。出巷用时相同，再优先腾出工位。
                    score = estimate + extra + delay + (new_stop if delay and dock_clear == inf else 0)
                    key = (score, dock_clear, int(delay > 0))
                    # 复算时刻只触发下一次检查。保留已通过占用检查且能立即慢行的方案。
                    continuous = extra > 0 and delay == 0
                    if key < best_key or (best is None and (key == best_key or continuous)):
                        if delay > self.sim.review_ms:
                            # 长等待留待后续事件重试，同时放弃该分支的试探让行。
                            if not inherited:
                                best_key, best, reason = key, None, cause
                            break
                        best_key = key
                        remaining = {k: probe for k, probe in bypassed.items() if k != resource}
                        best = (
                            {**trial_paths, vid: occupancy(car, car.plan + steps)},
                            {
                                **trial_choices,
                                vid: Decision(steps, cause, chain[-1] if chain else None, remaining),
                            },
                        )
                    break
                if reason is None:
                    reason = cause
                peer = cause.owner
                if (
                    peer is None
                    or cause.reason in {DEAD_END_OCCUPIED, ONCOMING_NO_TURN_LANE}
                    or cause.until is not None
                    or peer in chain
                    or peer == vid
                    or peer in trial_choices
                    or not self.eligible(self.sim.cars[peer])
                    or (returning and self.sim.cars[peer].job is not None)
                ):
                    break
                # 递归给占用者找让行方案，再用更新过的占用重试原候选。
                yielded, _ = self.select(peer, trial_paths, trial_choices, chain + (vid,))
                if yielded is None:
                    break
                trial_paths, trial_choices = yielded
        return best, reason or Block("waiting_for_lower_cost_route", "node:" + node)

    def idle_aisle_departures(self, car, node, heading, ready):
        # 回泊和让行都须先退出已占用的窄巷，避免只退到下一个巷内节点。
        aisle = self.road.aisle_at.get(node)
        if aisle is None:
            aisle = min(car.aisles, key=lambda a: (a.mouth, a.nodes))
        return self.road.leave_aisle(aisle, node, heading, ready, motion=car.motion)

    def release_idle_aisles(self, paths, chosen, blocked):
        # 空车留在巷内时，为等待进巷的车安排整段让行。
        for waiting, reason in blocked.items():
            if reason.reason != DEAD_END_OCCUPIED or reason.owner in chosen:
                continue
            car = self.sim.cars[reason.owner]
            if car.job or car.plan:
                continue
            escapes = self.idle_aisle_departures(car, car.node, car.heading, self.now)
            for actions in sorted(escapes, key=lambda steps: (steps[-1].end, steps[-1].dst)):
                steps, cause = fit(self.road, car.id, actions, paths, self.sim.closures)
                if (not steps or (steps[0].kind == "wait" and steps[0].end - self.now > self.sim.review_ms)
                        or self.dead_end_lock(car, steps, paths) or self.no_turn_lane_lock(car.id, steps, paths)
                        or self.aisle_lock(car.id, steps, paths)):
                    continue
                paths[car.id] = occupancy(car, steps)
                chosen[car.id] = Decision(steps, cause, waiting, {})
                break

    def decide(self, escape=()):
        self.escape = escape
        paths, chosen, blocked = self.paths.copy(), {}, {}
        # 按最后推进时刻和到单时间排序，回泊车辆排在搬运车辆之后。
        active = sorted(
            (
                v
                for v in self.sim.cars.values()
                if v.job and v.job.delivered is None and self.eligible(v)
            ),
            key=lambda v: (v.last_progress, v.job.release, v.id),
        )
        active.extend(
            sorted(
                (
                    v
                    for v in self.sim.cars.values()
                    if not v.job and not v.plan and self.sim.needs_standby(v)
                ),
                key=lambda v: (v.last_progress, v.id),
            )
        )
        for car in active:
            if car.id in chosen:
                continue
            result, reason = self.select(car.id, paths, chosen, ())
            if result is None:
                if not car.plan:
                    blocked[car.id] = reason
            else:
                paths, chosen = result
        self.release_idle_aisles(paths, chosen, blocked)
        return chosen, blocked
