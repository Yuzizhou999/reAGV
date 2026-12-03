import json
import unittest
from base64 import b64encode
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

from reagv import Dispatch, Warehouse, replay
from reagv.viewer import build_payload
from test_dispatch import ROOT, floor, order, vehicle


class StationTests(unittest.TestCase):
    def test_jxyg_order_at_location_mark_completes_and_replays(self):
        road = Warehouse.load(ROOT / "JXYG-2L.smap")
        pickup, dropoff = "B-R3-1-2-0", "B-R1-6-4-5"
        for role in ("pickup", "dropoff"):
            self.assertEqual(road.station(pickup, role), "LM21423")
            with self.assertRaisesRegex(ValueError, "未登记"):
                road.station("QB-R1-1-1-1", role)

        sim = Dispatch(road, [vehicle("V", "PP25102")])
        job = sim.submit({"taskId": "T", "payloadId": "pallet", "pickupBin": pickup, "dropoffBin": dropoff})
        sim.advance(200000)
        metrics, stops = replay(sim)
        self.assertEqual((metrics["completed"], metrics["cleared"], metrics["resourceOverlaps"]), (1, 1, 0))
        self.assertLess(job.picked, job.delivered)
        self.assertLess(job.delivered, job.cleared)
        services = [(s.kind, s.src, s.bin_name) for s in sim.cars["V"].history if s.kind in ("pickup", "dropoff")]
        self.assertEqual(services, [("pickup", "LM21423", pickup), ("dropoff", "AP20894", dropoff)])
        (task,) = sim.snapshot()["tasks"]
        self.assertEqual((task["pickupBin"], task["pickupNodeId"]), (pickup, "LM21423"))
        self.assertEqual((task["dropoffBin"], task["dropoffNodeId"]), (dropoff, "AP20894"))
        view = build_payload(sim, metrics, stops, {}, "JXYG-2L")
        self.assertIn("LM21423", view["stations"])
        self.assertEqual((view["orders"][0]["pickupBin"], view["orders"][0]["dropoffBin"]), (pickup, dropoff))

    def test_smap_accepts_only_declared_operations_of_each_named_bin(self):
        load = json.dumps([{"load": {"operation": "ForkLoad"}}])
        unload = json.dumps([{"unload": {"operation": "ForkUnload"}}])

        def bin_at(name, point, **task):
            properties = [{"key": "binTask", **task}] if task else []
            return {"instanceName": name, "pointName": point, "property": properties}

        kinds = {"N": "LocationMark", "L": "ActionPoint", "D": "ActionPoint", "P": "ActionPoint"}
        bins = [
            bin_at("out", "N", stringValue=load),
            bin_at("in", "N", value=b64encode(unload.encode()).decode("ascii")),
            bin_at("blank", "N", stringValue=""),
            bin_at("other", "N", stringValue=json.dumps([{"load": {"operation": "Inspect"}}])),
            bin_at("legacy", "L"),
            bin_at("pickup-only", "P", stringValue=load),
            bin_at("unmapped", "missing", stringValue=load),
        ]
        data = {
            "advancedPointList": [
                {"instanceName": node, "className": kind, "pos": {"x": i * 5, "y": 0}}
                for i, (node, kind) in enumerate(kinds.items())
            ],
            "advancedCurveList": [],
            "binLocationsList": [{"binLocationList": bins}],
        }
        with TemporaryDirectory() as folder:
            path = Path(folder) / "stations.smap"
            path.write_text(json.dumps(data), encoding="utf-8")
            road = Warehouse.load(path)
        sim = Dispatch(road, [])
        by_bin = {"taskId": "T", "payloadId": "pallet", "pickupBin": "out", "dropoffBin": "in"}
        for change, message in [
            ({"pickupBin": "in"}, "未配置取货"),
            ({"dropoffBin": "out"}, "未配置放货"),
            ({"pickupBin": "blank", "pickupNodeId": "N"}, "未登记"),
            ({"pickupBin": "other"}, "未登记"),
            ({"pickupBin": "unmapped"}, "不存在"),
            ({"dropoffNodeId": "D"}, "货位与导航点不一致"),
        ]:
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, message):
                sim.submit({**by_bin, **change})
        job = sim.submit({**by_bin, "pickupNodeId": "fork:N"})
        self.assertEqual((job.pickup, job.dropoff), ("N", "N"))
        self.assertEqual((job.pickup_bin, job.dropoff_bin), ("out", "in"))
        by_node = sim.submit(order("node-only", "N", "fork:N"))
        self.assertEqual((by_node.pickup, by_node.dropoff), ("N", "N"))
        self.assertEqual(sim.close("station:N", 0, 100), 0)
        for role in ("pickup", "dropoff"):
            self.assertEqual(road.station("legacy", role), "L")
            self.assertEqual(road.station("D", role), "D")
        with self.assertRaisesRegex(ValueError, "未配置放货"):
            road.station("fork:P", "dropoff")

    def test_replay_detects_swapped_bins_during_service_at_the_same_node(self):
        layout = floor({"P": (0, 0), "D": (8, 0), "E": (16, 0)}, [("P", "D"), ("D", "E")], ["D"])
        road = Warehouse(layout.points, layout.headings, layout.stations, {"upper": "P", "lower": "P"},
                         layout.edges.values(), bin_operations={"upper": {"pickup"}, "lower": {"pickup"}})
        sim = Dispatch(road, [vehicle("V", "P")])
        sim.submit({**order(), "pickupBin": "upper"})
        sim.advance(1)
        replay(sim)
        history = sim.cars["V"].history
        self.assertEqual((history[0].kind, history[0].bin_name), ("pickup", "upper"))
        history[0] = replace(history[0], bin_name="lower")
        with self.assertRaisesRegex(ValueError, "装卸动作与订单货位不一致"):
            replay(sim)
