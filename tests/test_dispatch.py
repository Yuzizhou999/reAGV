import json
import math
import unittest
from pathlib import Path

from reagv import Dispatch, Warehouse, replay
from reagv.model import Action, park
from reagv.pibt import PIBT
from reagv.traffic import fit
from reagv.warehouse import Edge

ROOT = Path(__file__).resolve().parents[1]


def floor(points, links, stations, standby_points=()):
    points = {n: complex(*xy) for n, xy in points.items()}
    edges = []
    for a, b in links:
        start, end = points[a], points[b]
        delta = end - start
        heading = math.atan2(delta.imag, delta.real)
        controls = start, start + delta / 3, end - delta / 3, end
        edges.append(Edge(a, b, controls, abs(delta), heading, heading, False))
    return Warehouse(
        points, dict.fromkeys(points, 0.0), set(stations), {}, edges, standby_points=standby_points
    )


def vehicle(name, node):
    return {"vehicleId": name, "initialNodeId": node}


def order(name="T", pickup="P", dropoff="D"):
    return {
        "taskId": name,
        "payloadId": "pallet-" + name,
        "pickupNodeId": pickup,
        "dropoffNodeId": dropoff,
        "pickupServiceMs": 1000,
        "dropoffServiceMs": 1000,
    }


class DispatchTests(unittest.TestCase):
    def setUp(self):
        self.road = floor(
            {"P": (0, 0), "D": (8, 0), "E": (16, 0), "Y": (4, 6)},
            [("P", "D"), ("P", "Y"), ("Y", "D"), ("D", "E")],
            ["P", "D"],
        )

    def test_exit_closed_then_released(self):
        sim = Dispatch(self.road, [vehicle("V", "P")])
        sim.close("edge:D>E", 0, 60000, "aisle_maintenance")
        sim.submit(order())
        sim.advance(30000)
        (task,) = sim.snapshot()["tasks"]
        self.assertEqual(task["status"], "blocked")
        self.assertEqual(task["reason"]["resource"], "edge:D>E")
        self.assertEqual(task["reason"]["reason"], "aisle_maintenance")
        self.assertEqual(task["payloadAt"], {"vehicle": "V", "node": "D"})
        sim.advance(60001)
        (task,) = sim.snapshot()["tasks"]
        self.assertEqual(task["status"], "completed")
        self.assertIsNone(task["clearedMs"])
        self.assertEqual(task["payloadAt"], {"node": "D"})
        sim.advance(70000)
        metrics, stops = replay(sim)
        self.assertEqual(metrics["cleared"], 1)
        self.assertEqual(metrics["stopCount"], 1)
        self.assertEqual(stops[0]["node"], "D")

    def test_reopening_competes_with_detour(self):
        for end, detours in [(1500, False), (300000, True)]:
            with self.subTest(end=end):
                sim = Dispatch(self.road, [vehicle("V", "P")])
                sim.close("edge:P>D", 0, end)
                sim.submit(order())
                sim.advance(70000)
                self.assertEqual(replay(sim)[0]["cleared"], 1)
                self.assertEqual(any(s.dst == "Y" for s in sim.cars["V"].history), detours)

    def test_wait_at_single_exit_instead_of_shuttling_in_a_blind_aisle(self):
        road = floor(
            {"S": (0, 0), "bay": (-1, 0), "end": (-2, 0), "P": (8, 0), "D": (16, 0), "E": (24, 0)},
            [("S", "bay"), ("bay", "end"), ("end", "bay"), ("bay", "S"),
             ("S", "P"), ("P", "D"), ("D", "E")], ["P", "D"], {"P": "park"},
        )
        self.assertEqual([e.dst for _, e in road.routes("S", 0, "P", False)], ["P"])
        self.assertEqual([e.dst for _, e in road.routes("S", 0, "end", False)], ["bay"])
        for has_job in (False, True):
            with self.subTest(has_job=has_job):
                sim = Dispatch(road, [vehicle("V", "S")], stop_cost_ms=20000)
                sim.close("edge:S>P", 0, 30000)
                if has_job:
                    sim.submit(order())
                sim.advance(29999)
                self.assertFalse(any(s.kind == "drive" and s.start < 30000 for s in sim.cars["V"].history))
                sim.advance(70000)
                drives = [s for s in sim.cars["V"].history if s.kind == "drive"]
                self.assertEqual((drives[0].src, drives[0].dst, drives[0].start), ("S", "P", 30000))
                self.assertEqual(replay(sim)[0]["cleared"], int(has_job))

    def test_detour_that_initially_heads_away_uses_its_real_completion_cost(self):
        road = floor(
            {"S": (0, 0), "B": (-2, 0), "C": (-2, 10), "P": (8, 0), "D": (16, 0), "E": (24, 0)},
            [("S", "B"), ("B", "S"), ("S", "P"), ("B", "C"), ("C", "P"),
             ("P", "D"), ("D", "E")], ["P", "D"],
        )
        at, heading = 0, 0
        for src, dst in (("S", "B"), ("B", "C"), ("C", "P")):
            steps = road.move(road.edges[src, dst], heading, False, dst == "P", at, None)
            at, heading = steps[-1].end, steps[-1].end_heading
        options = {e.dst: t for t, e in road.routes("S", 0, "P", False)}
        self.assertEqual(options["B"], at)
        sim = Dispatch(road, [vehicle("V", "S")])
        sim.close("edge:S>P", 0, at * 2)
        job = sim.submit(order())
        sim.advance(at * 3)
        self.assertEqual(job.picked, at + job.pickup_ms)
        self.assertEqual([s.dst for s in sim.cars["V"].history if s.kind == "drive"],
                         ["B", "C", "P", "D", "E"])
        self.assertEqual(replay(sim)[0]["cleared"], 1)

    def test_detour_is_rechecked_against_current_traffic_at_the_next_junction(self):
        road = floor(
            {"S": (0, 0), "B": (-0.4, 0), "C": (-0.4, 3), "P": (8, 0),
             "D": (16, 0), "E": (24, 0), "X": (4, -0.8), "Y": (4, -1.8), "Z": (4, -8)},
            [("S", "B"), ("B", "S"), ("S", "P"), ("B", "C"), ("C", "P"),
             ("P", "D"), ("D", "E"), ("X", "Y"), ("Y", "Z")], ["P", "D", "X", "Y"],
        )
        road.headings["X"] = road.headings["Y"] = -math.pi / 2
        for moves_away in (False, True):
            with self.subTest(moves_away=moves_away):
                sim = Dispatch(road, [vehicle("work", "S"), vehicle("peer", "X")], review_ms=15000)
                sim.submit({**order("peer-job", "X", "Y"), "pickupServiceMs": 300 if moves_away else 60000})
                sim.submit(order())
                sim.advance(45000)
                path = [s.dst for s in sim.cars["work"].history if s.kind == "drive"]
                self.assertEqual(path, ["B", "S", "P", "D", "E"] if moves_away else ["B", "C", "P", "D", "E"])
                self.assertEqual(replay(sim)[0]["cleared"], 1 + int(moves_away))

    def test_long_blockage_alone_does_not_send_the_vehicle_into_a_dead_end(self):
        road = floor(
            {"S": (0, 0), "bay": (-1, 0), "P": (8, 0), "D": (16, 0), "X": (4, 0.7)},
            [("S", "bay"), ("bay", "S"), ("S", "P"), ("P", "D")], ["P", "D"],
        )
        sim = Dispatch(road, [vehicle("carrier", "S"), vehicle("parked", "X")])
        job = sim.submit(order())
        sim.advance(3 * sim.recovery_ms)
        self.assertTrue(sim.cars["carrier"].recovering)
        self.assertEqual(job.block.owner, "parked")
        self.assertEqual(sim.cars["carrier"].history, [])
        self.assertEqual(replay(sim)[0]["travelM"], 0)

    def test_inherited_priority_and_transactional_backtracking(self):
        # The shorter J->P yield would cross the requester. J->X clears the junction.
        road = floor(
            {"P": (-3, 0), "J": (0, 0), "X": (0, 4), "D": (10, 0), "E": (16, 0)},
            [("P", "J"), ("J", "P"), ("J", "X"), ("J", "D"), ("D", "E")],
            ["P", "D"],
        )
        sim = Dispatch(road, [vehicle("carrier", "P"), vehicle("idle", "J")])
        sim.submit(order())
        sim.advance(90000)
        self.assertEqual(replay(sim)[0]["cleared"], 1)
        yields = [e for e in sim.events if e["kind"] == "yield"]
        self.assertEqual(
            [(e["vehicle"], e["forVehicle"], e["destination"]) for e in yields],
            [("idle", "carrier", "X")],
        )
        self.assertEqual([s.dst for s in sim.cars["idle"].history if s.kind == "drive"], ["X"])

    def test_multiple_exits_and_unreachable_order(self):
        road = floor(
            {"P": (0, 0), "D": (6, 0), "E": (12, 0), "X": (6, 6), "U": (20, 20)},
            [("P", "D"), ("D", "E"), ("D", "X")],
            ["P", "D", "U"],
        )
        sim = Dispatch(road, [vehicle("V", "P")])
        sim.close("edge:D>E", 0, 120000)
        sim.submit(order())
        sim.advance(60000)
        self.assertEqual(sim.cars["V"].node, "X")
        sim.submit(order("disconnected", "U", "D"))
        sim.advance(60000)
        task = sim.snapshot()["tasks"][-1]
        self.assertEqual(task["status"], "blocked")
        self.assertEqual(task["reason"]["reason"], "no_directed_route")
        self.assertEqual(task["payloadAt"], {"node": "U"})
        replay(sim)

    def test_live_closure_preserves_current_command(self):
        sim = Dispatch(self.road, [vehicle("V", "P")])
        sim.submit(order())
        sim.advance(2500)
        self.assertIn("edge", sim.snapshot()["tasks"][0]["payloadAt"])
        effective = sim.close("edge:P>D", 2500, 20000)
        self.assertEqual(effective, 9000)
        sim.advance(40000)
        self.assertEqual(replay(sim)[0]["cleared"], 1)

    def test_stop_penalty_can_favor_a_continuous_detour(self):
        road = floor(
            {"P": (-4, 0), "J": (0, 0), "D": (8, 0), "Y": (4, 2.6), "E": (16, 0)},
            [("P", "J"), ("J", "D"), ("J", "Y"), ("Y", "D"), ("D", "E")],
            ["P", "D"],
        )
        for cost, takes_detour in [(0, False), (2000, True)]:
            with self.subTest(stop_cost=cost):
                sim = Dispatch(road, [vehicle("V", "P")], stop_cost_ms=cost)
                sim.close("edge:J>D", 0, 7000)
                sim.submit(order())
                sim.advance(50000)
                self.assertEqual(replay(sim)[0]["cleared"], 1)
                self.assertEqual(any(s.dst == "Y" for s in sim.cars["V"].history), takes_detour)

    def test_first_exit_node_still_overlaps_dock(self):
        road = floor(
            {"P": (-5, 0), "D": (0, 0), "near": (1, 0), "clear": (4, 0)},
            [("P", "D"), ("D", "near"), ("near", "clear")],
            ["P", "D"],
        )
        sim = Dispatch(road, [vehicle("V", "P")])
        sim.submit(order())
        sim.advance(7900)
        (task,) = sim.snapshot()["tasks"]
        self.assertEqual(task["status"], "completed")
        self.assertIsNone(task["clearedMs"])
        self.assertEqual(task["payloadAt"], {"node": "D"})
        sim.advance(20000)
        self.assertEqual(replay(sim)[0]["cleared"], 1)
        self.assertEqual(sim.cars["V"].node, "clear")

    def test_irreducible_wait_cycle_keeps_pallet_and_explains_blocker(self):
        road = floor({"P": (-8, 0), "D": (0, 0)}, [("P", "D"), ("D", "P")], ["P", "D"])
        sim = Dispatch(road, [vehicle("carrier", "P"), vehicle("peer", "D")])
        sim.submit(order())
        sim.advance(60000)
        (task,) = sim.snapshot()["tasks"]
        self.assertEqual(task["status"], "blocked")
        self.assertEqual((task["reason"]["owner"], task["reason"]["resource"]), ("peer", "node:D"))
        self.assertEqual(task["payloadAt"], {"node": "P", "vehicle": "carrier"})
        self.assertTrue(any(e["kind"] == "recovery" for e in sim.events))
        self.assertEqual(replay(sim)[0]["completed"], 0)

    def test_replay_detects_crossing_without_a_shared_node(self):
        road = floor(
            {"A": (-5, 0), "B": (5, 0), "C": (0, -5), "D": (0, 5)}, [("A", "B"), ("C", "D")], []
        )
        sim = Dispatch(road, [
            vehicle("EW", "A"), {**vehicle("NS", "C"), "initialHeadingRad": math.pi / 2},
        ])
        sim.cars["EW"].history = list(road.move(road.edges["A", "B"], 0, False, False, 0, None))
        sim.cars["NS"].history = list(
            road.move(road.edges["C", "D"], math.pi / 2, False, False, 0, None)
        )
        sim.now = 3000
        with self.assertRaisesRegex(ValueError, "冲突"):
            replay(sim)

    def test_side_of_parked_car_conflicts_with_rotation(self):
        road = floor({"A": (0, 0), "B": (0, 1.35)}, [], [])
        turn = Action("turn", "A", "A", 0, math.pi / 2, 0, 1000)
        parked = Action("wait", "B", "B", 0, 0, 0, 1000)
        self.assertTrue(road.conflicts(turn, parked))

    def test_long_edges_release_passed_entrance_while_leader_moving(self):
        road = floor(
            {"F": (-9, 0), "J": (0, 0), "E": (9, 0)},
            [("F", "J"), ("J", "E")],
            [],
        )
        lead = Action("drive", "J", "E", 0, 0, 0, 9000)
        follow = Action("drive", "F", "J", 0, 0, 0, 6000)
        paths = {"lead": (lead, park("E", 0, lead.end))}
        self.assertTrue(road.conflicts(lead, follow))
        scheduled, reason = fit(road, "follow", (follow,), paths, ())
        self.assertEqual(scheduled, (follow,))
        self.assertIsNone(reason)
        held, cause = fit(road, "follow", (park("J", 0, 500, 1000),), paths, ())
        self.assertIsNotNone(cause.from_ms)
        self.assertLess(cause.until, lead.end)
        self.assertFalse(held)
        sim = Dispatch(road, [vehicle("lead", "J"), vehicle("follow", "F")])
        sim.cars["lead"].history.append(lead)
        sim.cars["follow"].history.append(follow)
        sim.now = 7000
        self.assertEqual(replay(sim)[0]["resourceOverlaps"], 0)

    def test_follower_matches_speed_of_slower_vehicle_ahead(self):
        road = floor(
            {"A": (0, 0), "B": (2, 0), "C": (4, 0), "D": (6, 0)},
            [("A", "B"), ("C", "D"), ("D", "C")],
            [],
        )
        sim = Dispatch(road, [vehicle("follow", "A"), vehicle("lead", "C")])
        planner = PIBT(sim, 5000)
        (motion,) = road.move(road.edges["A", "B"], 0, False, False, 0, None)
        (lead,) = road.move(road.edges["C", "D"], 0, True, False, 0, None)
        (opposite,) = road.move(road.edges["D", "C"], math.pi, True, False, 0, None)
        paced, extra = planner.pace("follow", (motion,), {"lead": (lead,)})
        self.assertEqual(paced[0].end, 2000)
        self.assertEqual(extra, 2000 - motion.end)
        self.assertEqual(planner.pace("follow", (motion,), {"lead": (opposite,)}), ((motion,), 0))

    def test_short_following_edges_release_space_as_the_leader_moves(self):
        road = floor(
            {"A": (0, 0), "B": (4, 0), "C": (8, 0), "D": (4, 4)},
            [("A", "B"), ("B", "C"), ("B", "A"), ("B", "D")], [],
        )
        follow = Action("drive", "A", "B", 0, 0, 0, 3000)
        lead = Action("drive", "B", "C", 0, 0, 0, 3000)
        turn_across = Action("drive", "B", "D", math.pi / 2, math.pi / 2, 0, 3000)
        oncoming = Action("drive", "B", "A", math.pi, math.pi, 0, 3000)
        self.assertTrue(road.conflicts(follow, lead))
        self.assertEqual(fit(road, "follow", (follow,), {"lead": (lead,)}, ()), ((follow,), None))
        self.assertEqual(list(road.conflict_windows(follow, turn_across)), [(0, 3000, 0, 3000)])
        self.assertEqual(list(road.conflict_windows(follow, oncoming)), [(0, 3000, 0, 3000)])
        self.assertEqual(list(road.conflict_windows(follow, park("B", 0, 0, 3000))), [(0, 3000, 0, 3000)])

    def test_safe_slow_following_is_kept_beyond_the_next_review(self):
        road = floor(
            {"A": (0, 0), "B": (4, 0), "C": (7, 0), "D": (9, 0),
             "E": (4, 8), "F": (4, 16)},
            [("A", "B"), ("B", "E"), ("E", "F"), ("C", "D")], ["B", "E"],
        )
        sim = Dispatch(road, [vehicle("follow", "A"), vehicle("lead", "C")])
        lead = Action("drive", "C", "D", 0, 0, 0, 4000)
        sim.cars["lead"].plan = (lead,)
        sim.cars["lead"].history.append(lead)
        job = sim.submit(order(pickup="B", dropoff="E"))
        sim.advance(0)
        (first,) = sim.cars["follow"].plan
        self.assertEqual((first.kind, first.start, first.end), ("drive", 0, 8000))
        self.assertEqual(job.vehicle, "follow")
        sim.advance(30000)
        self.assertEqual(replay(sim)[0]["cleared"], 1)

    def test_new_order_interrupts_return_at_end_of_issued_segment(self):
        links = [("P", "D"), ("D", "E"), ("E", "J"), ("J", "H")]
        road = floor(
            {"P": (0, 0), "D": (8, 0), "E": (16, 0), "J": (24, 0), "H": (32, 0)},
            links + [(b, a) for a, b in links],
            ["P", "D"],
            {"H": "park"},
        )
        sim = Dispatch(road, [vehicle("V", "P")])
        sim.submit(order())
        sim.advance(16000)
        state = sim.snapshot()["vehicles"]["V"]
        self.assertEqual(
            (state["standbyStatus"], state["from"], state["to"]), ("returning", "E", "J")
        )
        boundary = sim.cars["V"].plan[-1].end
        next_job = sim.submit(order("T2"))
        sim.advance(boundary - 1)
        self.assertIsNone(next_job.assigned)
        sim.advance(boundary)
        self.assertEqual(next_job.assigned, boundary)
        self.assertEqual(sim.cars["V"].plan[0].job, "T2")
        self.assertEqual(sim.cars["V"].plan[0].src, "J")
        sim.advance(120000)
        state = sim.snapshot()["vehicles"]["V"]
        self.assertEqual((state["standbyStatus"], state["node"]), ("parked", "H"))
        self.assertEqual(replay(sim)[0]["cleared"], 2)

    def test_standby_capacity_closure_and_charge_fallback(self):
        road = floor(
            {"A": (0, 0), "B": (0, 8), "H": (12, 0), "C": (8, 8)},
            [("A", "H"), ("B", "H"), ("B", "C")],
            [],
            {"H": "park", "C": "charge"},
        )
        sim = Dispatch(road, [vehicle("V1", "A"), vehicle("V2", "B")])
        sim.close("node:H", 0, 10000)
        sim.advance(5000)
        left, right = sim.snapshot()["vehicles"].values()
        self.assertEqual((left["standbyStatus"], left["node"]), ("waiting_for_standby", "A"))
        self.assertEqual((right["standbyStatus"], right["standbyNode"]), ("returning", "C"))
        sim.advance(25000)
        left, right = sim.snapshot()["vehicles"].values()
        self.assertEqual((left["standbyStatus"], left["node"]), ("parked", "H"))
        self.assertEqual((right["standbyStatus"], right["node"]), ("parked", "C"))
        self.assertEqual(replay(sim)[0]["parkedVehicles"], 2)

    def test_jxyg_four_forks_and_live_orders(self):
        case = json.loads((ROOT / "scenarios/four-forks.json").read_bytes())
        road = Warehouse.load(ROOT / "JXYG-2L.smap")
        sim = Dispatch(road, case["vehicles"])
        starts = {node for node, _ in sim.starts.values()}
        self.assertEqual(len(starts), 4)
        self.assertSetEqual(starts, {"PP20251", "PP25102", "CP25093", "AP24852"})
        self.assertTrue(starts <= road.standby_points.keys())
        for row in case["tasks"][:4]:
            sim.submit(row)
        sim.advance(20000)
        first = next(s for s in sim.cars["fork-004"].history if s.kind == "drive")
        self.assertEqual((first.src, first.dst), ("PP25102", "LM24046"))
        self.assertGreater(first.start, 0)
        self.assertEqual(len(sim.snapshot()["tasks"]), 4)
        for row in case["tasks"][4:]:
            sim.submit(row)
        sim.advance(20000)
        self.assertIn("pending", {t["status"] for t in sim.snapshot()["tasks"]})
        sim.advance(case["endTimeMs"])
        metrics, stops = replay(sim)
        self.assertEqual((len(sim.cars), metrics["completed"], metrics["cleared"]), (4, 16, 16))
        self.assertEqual(metrics["parkedVehicles"], 4)
        self.assertEqual(metrics["resourceOverlaps"], 0)
        self.assertEqual((len(road.no_turn_nodes), len(road.no_turn_edges)), (11, 14))
        self.assertFalse(any(
            step.kind == "turn" and step.src in road.no_turn_nodes
            for car in sim.cars.values() for step in car.history
        ))
        self.assertSetEqual(
            {v.node for v in sim.cars.values()}, {"PP20251", "PP25102", "AP24846", "AP24852"}
        )
        self.assertEqual(road.standby_points["CP25093"], "charge")
        for left, right in (("T09", "T10"), ("T11", "T12"), ("T15", "T16")):
            first, second = sorted((sim.orders[left], sim.orders[right]), key=lambda j: j.delivered)
            self.assertEqual(first.dropoff, second.dropoff)
            self.assertLessEqual(first.cleared, second.delivered - second.dropoff_ms)
        self.assertEqual(sum(not s["beforeStart"] for s in stops), metrics["stopCount"])
        for row in sim.snapshot()["tasks"]:
            self.assertLess(row["deliveredMs"], row["clearedMs"])
            self.assertEqual(row["status"], "completed")
        self.assertEqual(
            sum(
                metrics[k]
                for k in (
                    "driveMs",
                    "rotationMs",
                    "serviceMs",
                    "idleMs",
                    "travelWaitMs",
                    "beforeStartWaitMs",
                )
            ),
            4 * sim.now,
        )

    def test_jxyg_shared_aisle_with_different_release_times(self):
        case = json.loads((ROOT / "scenarios/four-forks.json").read_bytes())
        sim = Dispatch(Warehouse.load(ROOT / "JXYG-2L.smap"), case["vehicles"])
        for row in case["tasks"][:8]:
            sim.submit(row)
        for i, row in enumerate(case["tasks"][8:]):
            sim.submit({**row, "releaseTimeMs": 310000 + i // 2 * 120000})
        sim.advance(case["endTimeMs"])
        metrics, _ = replay(sim)
        self.assertEqual((metrics["cleared"], metrics["parkedVehicles"]), (16, 4))
        self.assertEqual(metrics["resourceOverlaps"], 0)
        escapes = [e for e in sim.events if e.get("reason") == "wait_cycle"]
        for e in escapes:
            car = sim.cars[e["vehicle"]]
            issued = e["timeMs"]
            batch_end = next(end for start, end in car.commitments if start == issued)
            self.assertTrue(
                any(
                    a.kind == "drive" and a.src == e["node"] and issued <= a.start < batch_end
                    for a in car.history
                )
            )
