import json
import unittest
from itertools import pairwise

from reagv import Dispatch, Warehouse, replay
from reagv.model import park
from test_dispatch import ROOT, floor, order, vehicle


class SharedColumnTests(unittest.TestCase):
    def test_four_forks_with_distributed_orders_and_shared_columns(self):
        case = json.loads((ROOT / "scenarios/four-forks-shared-columns.json").read_bytes())
        road = Warehouse.load(ROOT / "JXYG-2L.smap")
        sim = Dispatch(road, case["vehicles"])
        orders = {row["taskId"]: sim.submit(row) for row in case["tasks"]}
        for role in ("pickupBin", "dropoffBin"):
            bins = [row[role] for row in case["tasks"]]
            self.assertEqual({name.split("-")[1] for name in bins}, {"R1", "R2", "R3", "R4"})
            self.assertGreater(max(road.points[road.bins[name]].real for name in bins)
                               - min(road.points[road.bins[name]].real for name in bins), 180)

        # This column is a single aisle with connected slots, including those without orders.
        column = [road.bins[f"B-R1-6-4-{slot}"] for slot in range(6)]
        for outer, inner in pairwise(column):
            self.assertIn((outer, inner), road.edges)
            self.assertIn((inner, outer), road.edges)
        first_batch = [orders[f"T{i:02d}"] for i in range(1, 5)]
        self.assertEqual({t.release for t in first_batch}, {0})
        self.assertTrue({t.pickup for t in first_batch} <= set(column))
        self.assertEqual(len({t.pickup for t in first_batch}), 4)
        aisle = road.aisle_at[column[0]]
        self.assertEqual((aisle.mouth, aisle.nodes), ("LM20150", tuple(column)))

        sim.advance(case["endTimeMs"])
        metrics, stops = replay(sim)
        for key in ("released", "completed", "cleared"):
            self.assertEqual(metrics[key], 36)
        self.assertEqual(metrics["parkedVehicles"], 4)
        self.assertEqual(metrics["resourceOverlaps"], 0)
        self.assertFalse(any(s["task"] == "T17" and s["node"] in {"LM24755", "LM24754"}
                             and not s["beforeStart"] for s in stops))
        self.assertLess(sum(s["task"] == "T24" and not s["beforeStart"] for s in stops), 5)
        self.assertEqual(len({t.vehicle for t in first_batch}), 4)
        mouth_pose = park(aisle.mouth, road.edges[column[0], aisle.mouth].exit, 0)
        visits = {}
        for job in first_batch:
            drives = [s for s in sim.cars[job.vehicle].history if s.job == job.id and s.kind == "drive"]
            (entry,) = [i for i, s in enumerate(drives) if s.src == aisle.mouth and s.dst == column[0]]
            outbound = next(i for i in range(entry + 1, len(drives)) if drives[i].dst == aisle.mouth)
            clear = next(s.end for s in drives[outbound:] if s.dst not in column
                         and not road.conflicts(mouth_pose, park(s.dst, s.end_heading, s.end)))
            visits[job.id] = (drives[entry].start, clear)
        for (_, clear), (entry, _) in pairwise(sorted(visits.values())):
            self.assertLessEqual(clear, entry)

        self.assertTrue(any(e["kind"] == "blocked" and e["task"] in visits
                            and e["reason"]["reason"] == "dead_end_occupied"
                            for e in sim.events))
        for stop in stops:
            task = stop["task"]
            if task not in visits or stop["endMs"] > visits[task][0]:
                continue
            if any(entry < stop["endMs"] and stop["startMs"] < clear for entry, clear in visits.values()):
                vid = stop["vehicle"]
                heading = next((s.end_heading for s in reversed(sim.cars[vid].history)
                                if s.end <= stop["startMs"]), sim.starts[vid][1])
                self.assertNotIn(stop["node"], aisle.nodes)
                self.assertFalse(road.conflicts(mouth_pose, park(stop["node"], heading, 0)))
        self.assertFalse(any(e["kind"] == "yield" and e.get("task") in {"T02", "T04"}
                             and e["forVehicle"] in {"fork-002", "fork-004"} for e in sim.events))

        shared = [orders["T05"], orders["T06"]]
        self.assertEqual({t.dropoff_bin for t in shared}, {"B-R2-7-4-0", "B-R2-7-4-8"})
        self.assertEqual({t.dropoff for t in shared}, {"LM24566"})
        self.assertEqual(len({t.release for t in shared}), 1)
        self.assertEqual(len({t.vehicle for t in shared}), 2)
        first, second = sorted(shared, key=lambda t: t.delivered)
        self.assertLessEqual(first.cleared, second.delivered - second.dropoff_ms)

        # T06 must start toward the mouth and reserve the full aisle exit before unloading.
        completed, arriving = orders["T06"], orders["T07"]
        aisle = road.aisle_at[completed.dropoff]
        car = sim.cars[completed.vehicle]
        (issued, batch_end) = next((start, end) for start, end in car.commitments
                                   if start < completed.delivered < end)
        self.assertLess(issued, completed.delivered - completed.dropoff_ms)
        self.assertLess(completed.cleared, batch_end)
        exit_steps = [s for s in car.history if completed.delivered <= s.start < batch_end]
        exit_drives = [s for s in exit_steps if s.kind == "drive"]
        self.assertEqual((exit_drives[0].src, exit_drives[0].dst), (completed.dropoff, aisle.mouth))
        self.assertFalse(any(s.kind == "wait" for s in exit_steps))
        visited = [exit_drives[0].src, *(s.dst for s in exit_drives)]
        self.assertEqual(len(visited), len(set(visited)))
        last = exit_drives[-1]
        self.assertFalse(road.blocks_aisle_mouth(aisle, park(last.dst, last.end_heading, last.end)))
        next_entry = next(s.start for s in sim.cars[arriving.vehicle].history
                          if s.job == arriving.id and s.kind == "drive" and s.dst == aisle.nodes[0])
        self.assertLessEqual(batch_end, next_entry)

    def test_opposite_traffic_waits_outside_a_no_turn_lane(self):
        layout = floor(
            {"W": (-10, 0), "A": (0, 0), "B": (16, 0), "E": (26, 0),
             "X": (-4, 0), "Y": (20, 0), "D1": (-4, -6), "D2": (20, 6),
             "F1": (-4, -10), "F2": (20, 10)},
            [("W", "A"), ("E", "B"), ("A", "B"), ("B", "A"), ("A", "X"), ("B", "Y"),
             ("X", "D1"), ("Y", "D2"), ("D1", "F1"), ("D2", "F2")], ["W", "E", "D1", "D2"],
        )
        road = Warehouse(layout.points, layout.headings, layout.stations, {}, layout.edges.values(),
                         no_turn_nodes={"A", "B"})
        sim = Dispatch(road, [vehicle("eastbound", "W"), vehicle("westbound", "E")])
        sim.submit(order("east", "W", "D2"))
        sim.submit(order("west", "E", "D1"))
        sim.advance(90000)
        drives = {vid: [s for s in car.history if s.kind == "drive"] for vid, car in sim.cars.items()}
        east_out = next(s.end for s in drives["eastbound"] if (s.src, s.dst) == ("B", "Y"))
        west_in = next(s.start for s in drives["westbound"] if (s.src, s.dst) == ("E", "B"))
        self.assertLessEqual(east_out, west_in)
        self.assertTrue(any(e.get("reason", {}).get("reason") == "oncoming_no_turn_lane"
                            for e in sim.events if e["kind"] == "blocked"))
        self.assertEqual(replay(sim)[0]["cleared"], 2)

    def test_idle_vehicle_can_yield_only_with_a_clear_aisle_exit(self):
        road = floor(
            {"Q": (-8, 0), "M": (0, 0), "P": (0, 3), "F": (0, 20),
             "Y": (0, -4), "D": (8, 0), "E": (16, 0)},
            [("Q", "M"), ("M", "P"), ("P", "M"), ("P", "F"), ("F", "P"),
             ("M", "Y"), ("M", "D"), ("D", "E")], ["P", "F", "D"],
        )
        sim = Dispatch(road, [vehicle("work", "Q"), vehicle("idle", "F")])
        sim.close("edge:M>Y", 0, 30000)
        sim.close("edge:M>D", 0, 60000)
        job = sim.submit(order())
        sim.advance(5000)
        self.assertEqual(job.vehicle, "work")
        self.assertFalse(sim.cars["idle"].history)
        sim.advance(120000)
        idle_drives = [s for s in sim.cars["idle"].history if s.kind == "drive"]
        self.assertEqual([(s.src, s.dst) for s in idle_drives], [("F", "P"), ("P", "M"), ("M", "Y")])
        self.assertGreaterEqual(idle_drives[-1].start, 30000)
        entry = next(s.start for s in sim.cars["work"].history if (s.src, s.dst) == ("M", "P"))
        self.assertLessEqual(idle_drives[-1].end, entry)
        self.assertEqual(replay(sim)[0]["cleared"], 1)
