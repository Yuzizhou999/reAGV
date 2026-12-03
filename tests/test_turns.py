import math
import unittest
from dataclasses import replace

from shapely.geometry import Polygon

from reagv import Dispatch, VehicleMotion, Warehouse, replay
from reagv.model import Action, park
from reagv.pibt import PIBT
from reagv.warehouse import angle, corners
from test_dispatch import floor, order, vehicle


def warehouse(base, nodes, **options):
    return Warehouse(
        base.points, base.headings, base.stations, base.bins, base.edges.values(),
        no_turn_nodes=nodes, **options,
    )


class TurnTests(unittest.TestCase):
    def test_rolling_junction_and_station_use_only_the_estimated_drive_time(self):
        height = 8 * math.tan(math.radians(1.25))
        base = floor({"P": (0, 0), "J": (8, 0), "D": (16, height), "E": (24, height)},
                     [("P", "J"), ("J", "D"), ("D", "E")], ["P", "D"])
        for restricted in (set(), {"J", "D"}):
            with self.subTest(no_turn_nodes=restricted):
                road = warehouse(base, restricted)
                sim = Dispatch(road, [vehicle("v", "P")])
                eta = road.trip_time("P", 0, "D", True)
                self.assertEqual(eta, sum(road.edges[k].time(True) for k in [("P", "J"), ("J", "D")]))
                job = sim.submit(order())
                sim.advance(40000)
                metrics, _ = replay(sim)
                self.assertEqual((metrics["cleared"], metrics["rotationMs"]), (1, 0))
                self.assertEqual(job.delivered - job.dropoff_ms - job.picked, eta)
                pickup, first, second, dropoff, leave = sim.cars["v"].history
                self.assertEqual([a.kind for a in (pickup, first, second, dropoff, leave)],
                                 ["pickup", "drive", "drive", "dropoff", "drive"])
                self.assertEqual(first.end, second.start)
                self.assertEqual(second.heading, first.end_heading)
                self.assertAlmostEqual(math.degrees(angle(second.heading, road.edges["J", "D"].entry)), 1.25)
                self.assertEqual(second.end_heading, dropoff.heading)
                self.assertEqual(dropoff.heading, road.headings["D"])

    def test_vehicles_share_map_but_have_different_routes_reservations_and_audits(self):
        height = 8 * math.tan(math.radians(1.25))
        road = warehouse(floor(
            {"near": (-8, -6), "far": (-20, 0), "P": (-8, 0), "J": (0, 0),
             "D": (8, height), "E": (16, height)},
            [("near", "P"), ("far", "P"), ("P", "J"), ("J", "D"), ("D", "E")], ["P", "D"]
        ), {"J"}, heading_tolerance_deg=0.5)
        sim = Dispatch(road, [vehicle("strict", "near"),
                              {**vehicle("flex", "far"), "motion": {"heading_tolerance_deg": 2.0}}])
        strict, flex = (sim.cars[k].motion for k in ("strict", "flex"))
        planner = PIBT(sim, 5000)
        for motion, feasible in ((strict, False), (flex, True), (strict, False)):
            self.assertEqual(math.isfinite(road.trip_time("P", 0, "D", True, motion=motion)), feasible)
            self.assertEqual(planner.can_leave(park("J", 0, 0), park("far", 0, 0), motion=motion), feasible)
        edge = road.edges["P", "J"]
        narrow, = road.move(edge, 0, True, False, 0, None, motion=strict)
        wide, = road.move(edge, 0, True, False, 0, None, motion=flex)
        self.assertGreater(road.shape(wide).area, road.shape(narrow).area)
        for start, end, band in road.windows(wide):
            center = road.points["P"] + edge.length * wide.fraction_at((start + end) / 2)
            for sign in (-1, 1):
                self.assertTrue(band.covers(Polygon(corners(center, sign * math.radians(2)))))
        job = sim.submit(order())
        sim.advance(80000)
        self.assertEqual(job.vehicle, "flex")
        self.assertEqual(replay(sim)[0]["cleared"], 1)
        car = sim.cars["flex"]
        i = next(i for i, a in enumerate(car.history) if a.src == "J")
        drive = car.history[i]
        car.history[i] = replace(drive, tracking_bound_rad=0)
        with self.assertRaisesRegex(ValueError, "预留包络"):
            replay(sim)
        car.history[i] = drive
        car.motion = strict
        with self.assertRaisesRegex(ValueError, "车辆航向容差"):
            replay(sim)

    def test_fixed_heading_at_rest_and_zero_length_connectors_require_a_real_turn(self):
        base = floor({"A": (0, 0), "B": (0, 0)}, [("A", "B")], ["B"])
        edge = base.edges["A", "B"]
        off = math.radians(1)
        base.headings["B"] = off
        road = warehouse(base, {"A", "B"}, no_turn_edges={("A", "B")})
        self.assertEqual(road.goal_alignment_ms("B", 0), math.inf)
        self.assertEqual(road.move(edge, off, False, False, 0, None), ())
        self.assertEqual(road.move(edge, 0, False, True, 0, None), ())
        self.assertEqual(road.trip_time("A", 0, "B", False), math.inf)
        allowed = warehouse(base, {"A"}, no_turn_edges={("A", "B")})
        drive, turn = allowed.move(edge, 0, False, True, 0, None)
        self.assertEqual((drive.heading, drive.end_heading), (0, 0))
        self.assertEqual((turn.kind, turn.src, turn.heading, turn.end_heading), ("turn", "B", 0, off))
        self.assertEqual(allowed.trip_time("A", 0, "B", False), turn.end)

    def test_supplied_vehicle_model_provides_both_route_eta_and_issued_duration(self):
        class SlowApproach(VehicleMotion):
            def travel_profile(self, edge, loaded):
                duration, timing = super().travel_profile(edge, loaded)
                return 2 * duration, timing

        road = floor({"P": (0, 0), "D": (8, 0), "E": (16, 0)}, [("P", "D"), ("D", "E")], ["P", "D"])
        model = SlowApproach()
        sim = Dispatch(road, [{**vehicle("v", "P"), "motion": model}])
        estimate = road.trip_time("P", 0, "D", True, motion=model)
        self.assertEqual(estimate, 2 * road.trip_time("P", 0, "D", True))
        job = sim.submit(order())
        sim.advance(60000)
        self.assertEqual(job.delivered - job.dropoff_ms - job.picked, estimate)
        self.assertEqual(replay(sim)[0]["cleared"], 1)

    def test_small_reverse_alignment_wraps_and_is_reserved_in_every_time_band(self):
        base = floor({"J": (0, 0), "D": (12, 0)}, [("J", "D")], [])
        edge = replace(base.edges["J", "D"], entry=math.pi, exit=math.pi, reverse=True)
        base.edges["J", "D"] = edge
        road = warehouse(base, {"J"})
        incoming = -math.pi + math.radians(1.75)
        drive, = road.move(edge, incoming, False, False, 0, None)
        self.assertEqual((drive.kind, drive.heading, drive.end_heading), ("drive", incoming, math.pi))
        whole = road.shape(drive)
        for start, end, band in road.windows(drive):
            for at in (start, (start + end) / 2, end):
                fraction = drive.fraction_at(at)
                heading = edge.entry + (1 - fraction) * angle(edge.entry, incoming)
                body = Polygon(corners(12 * fraction, heading))
                self.assertTrue(whole.covers(body) and band.covers(body))
        self.assertEqual(road.move(edge, math.pi + math.radians(2.01), False, False, 0, None), ())
        strict = warehouse(base, {"J"}, heading_tolerance_deg=0)
        self.assertEqual(strict.move(edge, incoming, False, False, 0, None), ())
        self.assertEqual(len(strict.move(edge, -math.pi, False, False, 0, None)), 1)

    def test_large_angle_takes_a_legal_approach_or_reports_blockage(self):
        points = {"P": (0, -8), "A": (-6, 0), "J": (0, 0), "D": (8, 0), "E": (16, 0)}
        links = [("P", "J"), ("J", "D"), ("D", "E")]
        road = warehouse(floor(points, links, ["P", "D"]), {"J"})
        sim = Dispatch(road, [vehicle("v", "P")])
        sim.submit(order())
        sim.advance(30000)
        self.assertEqual(sim.snapshot()["tasks"][0]["status"], "blocked")
        self.assertEqual(sim.cars["v"].history, [])
        self.assertFalse(PIBT(sim, 5000).can_leave(park("J", math.pi / 2, 0), park("E", 0, 0)))

        road = warehouse(floor(points, links + [("P", "A"), ("A", "J")], ["P", "D"]), {"J"})
        sim = Dispatch(road, [vehicle("v", "P")])
        sim.submit(order())
        sim.advance(80000)
        self.assertEqual(replay(sim)[0]["cleared"], 1)
        drives = [a.dst for a in sim.cars["v"].history if a.kind == "drive"]
        self.assertEqual(drives, ["A", "J", "D", "E"])

    def test_fixed_heading_station_can_be_reapproached_after_arriving_misaligned(self):
        base = floor(
            {"P": (0, 0), "N": (0, 5), "W": (-8, 5), "U": (-8, 0), "D": (8, 0), "E": (16, 0)},
            [("P", "N"), ("N", "W"), ("W", "U"), ("U", "P"), ("P", "D"), ("D", "E")],
            ["P", "D"],
        )
        road = warehouse(base, {"P"})
        sim = Dispatch(road, [{**vehicle("v", "P"), "initialHeadingRad": math.pi / 2}])
        sim.submit(order())
        sim.advance(100000)
        self.assertEqual(replay(sim)[0]["cleared"], 1)
        self.assertEqual([a.dst for a in sim.cars["v"].history if a.kind == "drive"],
                         ["N", "W", "U", "P", "D", "E"])
        self.assertFalse(any(a.kind == "turn" and a.src == "P" for a in sim.cars["v"].history))

    def test_return_to_a_junction_with_a_new_feasible_departure_is_a_valid_detour(self):
        base = floor(
            {"J": (0, 0), "N": (0, 2), "A": (0, 5), "B": (-5, 5), "C": (-5, 0), "D": (8, 0)},
            [("J", "N"), ("N", "D"), ("J", "A"), ("A", "B"), ("B", "C"), ("C", "J"), ("J", "D")],
            ["D"],
        )
        road = warehouse(base, {"J"})
        options = road.routes("J", math.pi / 2, "D", False)
        self.assertEqual([e.dst for _, e in options], ["N", "A"])
        start, heading = 0, math.pi / 2
        for src, dst in (("J", "A"), ("A", "B"), ("B", "C"), ("C", "J"), ("J", "D")):
            steps = road.move(road.edges[src, dst], heading, False, dst == "D", start, None)
            start, heading = steps[-1].end, steps[-1].end_heading
        self.assertEqual(options[1][0], start)

    def test_free_heading_pickup_is_approached_from_a_viable_loaded_direction(self):
        base = floor(
            {"S": (0, -8), "A": (-6, 0), "P": (0, 0), "D": (8, 0), "E": (16, 0)},
            [("S", "P"), ("S", "A"), ("A", "P"), ("P", "D"), ("D", "E")], ["P", "D"],
        )
        base.headings["P"] = math.pi / 2
        road = warehouse(base, {"P"}, free_heading={"P"})
        sim = Dispatch(road, [vehicle("v", "S")])
        sim.submit(order())
        sim.advance(100000)
        self.assertEqual(replay(sim)[0]["cleared"], 1)
        self.assertEqual([a.dst for a in sim.cars["v"].history if a.kind == "drive"],
                         ["A", "P", "D", "E"])

    def test_edge_restriction_and_independent_heading_audit(self):
        base = floor({"A": (0, 0), "J": (8, 0), "D": (16, 0)}, [("A", "A"), ("A", "J"), ("J", "D")], [])
        road = warehouse(base, {"J"}, no_turn_edges={("A", "A"), ("A", "J")})
        sim = Dispatch(road, [{**vehicle("v", "A"), "initialHeadingRad": math.pi / 2}])
        motion = road.move(road.edges["A", "J"], math.pi / 2, False, False, 0, None)
        self.assertEqual([a.kind for a in motion], ["turn", "drive"])
        car = sim.cars["v"]
        car.history = list(motion)
        arrived = motion[-1].end
        sim.now = arrived + 100
        replay(sim)
        turn = Action("turn", "J", "J", 0, math.radians(1), arrived, sim.now)
        car.history.append(turn)
        with self.assertRaisesRegex(ValueError, "禁止原地旋转"):
            replay(sim)
        car.history[-1] = replace(turn, kind="wait")
        with self.assertRaisesRegex(ValueError, "静止动作改变"):
            replay(sim)
        drive, = road.move(road.edges["J", "D"], 0, False, False, arrived, None)
        car.history[-1] = replace(drive, heading=math.radians(5))
        with self.assertRaisesRegex(ValueError, "不连续"):
            replay(sim)
