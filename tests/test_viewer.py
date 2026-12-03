import json
import math
import re
import unittest
from dataclasses import asdict
from pathlib import Path
from tempfile import TemporaryDirectory

from shapely.geometry import Polygon

from reagv import Dispatch, Warehouse, replay
from reagv.viewer import build_payload, write_viewer
from test_dispatch import floor, order, vehicle

ROOT = Path(__file__).resolve().parents[1]


class ViewerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = json.loads((ROOT / "scenarios/four-forks.json").read_bytes())
        cls.road = Warehouse.load(ROOT / "JXYG-2L.smap")

    def simulate(self, until):
        sim = Dispatch(self.road, self.case["vehicles"], **self.case.get("settings", {}))
        for row in self.case["tasks"]:
            sim.submit(row)
        sim.advance(until)
        return sim

    def test_complete_replay_ends_when_fleet_has_parked(self):
        sim = self.simulate(self.case["endTimeMs"])
        metrics, stops = replay(sim)
        view = build_payload(sim, metrics, stops, self.case, "JXYG-2L")
        parked = [e["timeMs"] for e in view["events"] if e.get("standbyStatus") == "parked"]
        self.assertEqual(view["end"], max(parked))
        self.assertGreater(view["end"], metrics["lastClearMs"])
        self.assertEqual(metrics["parkedVehicles"], 4)
        self.assertLess(view["end"], sim.now)
        self.assertEqual(len(view["cars"]), 4)
        self.assertEqual(len(view["orders"]), 16)
        self.assertEqual(len(view["edges"]), len(self.road.edges))
        for job in view["orders"]:
            self.assertEqual(job["pickup"], self.road.bins.get(job["pickupBin"], job["pickupBin"]))
            self.assertIn(job["dropoff"], view["stations"])
        self.assertEqual(sum(not s["beforeStart"] for s in view["stops"]), metrics["stopCount"])

    def test_cutoff_preserves_issued_motion_without_future_decisions(self):
        road = floor({"S": (-8, 0), "P": (0, 0), "D": (24, 0), "E": (32, 0)},
                     [("S", "P"), ("P", "D"), ("D", "E")], ["P", "D"])
        case = {"tasks": [order()]}
        for cutoff in (0, 1000, 20000):
            with self.subTest(cutoff=cutoff):
                sim = Dispatch(road, [{**vehicle("v", "S"), "initialHeadingRad": math.pi / 2}])
                sim.submit(case["tasks"][0])
                sim.advance(cutoff)
                view = build_payload(sim, *replay(sim), case, "test")
                self.assertEqual(view["end"], cutoff)
                self.assertEqual({o["id"] for o in view["orders"]}, sim.released)
                for car in view["cars"]:
                    live = sim.cars[car["id"]]
                    self.assertTrue(all(issued <= cutoff for issued, _ in car["commitments"]))
                    self.assertEqual(
                        [a for a in car["actions"] if a["end"] > cutoff],
                        [asdict(a) for a in live.plan],
                    )
                if cutoff == 0:
                    turn, drive = view["cars"][0]["actions"]
                    self.assertEqual((turn["kind"], drive["kind"], drive["start"]),
                                     ("turn", "drive", 1000))

    def test_replay_commitments_match_live_plan_at_past_times(self):
        whole = self.simulate(self.case["endTimeMs"])
        view = build_payload(whole, *replay(whole), self.case, "JXYG-2L")
        for time in (0, 20000, 347712, 536000):
            with self.subTest(time=time):
                live = self.simulate(time)
                for car in view["cars"]:
                    limit = max(
                        (end for issued, end in car["commitments"] if issued <= time), default=time
                    )
                    self.assertEqual(
                        [a for a in car["actions"] if a["end"] > time and a["start"] < limit],
                        [asdict(a) for a in live.cars[car["id"]].plan],
                    )

    def test_reservation_layer_uses_dispatch_shapes(self):
        sim = self.simulate(0)
        view = build_payload(sim, *replay(sim), self.case, "JXYG-2L")
        self.assertEqual(view["bodySize"], [2.0, 1.0])
        for car in view["cars"]:
            self.assertEqual(len(car["actions"]), len(car["reservations"]))
            for action, index in zip(sim.cars[car["id"]].plan, car["reservations"], strict=True):
                if action.kind in ("drive", "turn"):
                    self.assertTrue(
                        Polygon(view["envelopes"][index]).equals(sim.road.shape(action))
                    )
                else:
                    self.assertIsNone(index)

    def test_empty_offline_export_preserves_literal_names(self):
        sim = Dispatch(self.road, self.case["vehicles"])
        sim.advance(125)
        name = '地图</script><b>&"'
        case = {"tasks": [], "scenarioId": name}
        with TemporaryDirectory() as folder:
            target = Path(folder) / "out" / "回放.html"
            write_viewer(target, sim, *replay(sim), case, name)
            html = target.read_text(encoding="utf-8")
        embedded = re.search(r'<script\b[^>]*\bid="replay-data"[^>]*>([^<]*)</script>', html)
        view = json.loads(embedded[1])
        self.assertEqual((view["scenario"], view["map"], view["end"]), (name, name, 125))
        self.assertEqual((view["orders"], view["stops"]), ([], []))
        self.assertNotIn("/* REPLAY_DATA */", html)
        self.assertNotRegex(html, r"<(?:script|link)\b[^>]*(?:src|href)=")
