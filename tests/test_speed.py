import json
import math
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

from shapely.geometry import box

from reagv import Dispatch, DriveSpeeds, SpeedZone, Warehouse, replay
from reagv.warehouse import Edge, bezier
from test_dispatch import floor, order, vehicle


def with_zones(road, zones):
    return Warehouse(
        road.points, road.headings, road.stations, road.bins, road.edges.values(),
        speed_zones=zones,
    )


class SpeedTests(unittest.TestCase):
    def test_overlapping_zones_position_reservation_and_replay(self):
        road = with_zones(
            floor({"P": (0, 0), "D": (12, 0), "E": (18, 0)}, [("P", "D"), ("D", "E")], ["P", "D"]),
            [SpeedZone(box(3, -1, 9, 1), 0.5, 0.25), SpeedZone(box(6, -1, 12, 1), 0.3, 0.5)],
        )
        edge = road.edges["P", "D"]
        # Empty: 3/1.5 + 3/0.5 + 6/0.3. Loaded: 3/1 + 6/0.25 + 3/0.5.
        self.assertEqual((edge.time(False), edge.time(True)), (28000, 33000))
        sim = Dispatch(road, [vehicle("v", "P")])
        sim.submit(order())
        sim.advance(16000)
        drive = sim.cars["v"].plan[0]
        self.assertEqual(sim.snapshot()["tasks"][0]["payloadAt"]["fraction"], 0.5)
        self.assertEqual(replay(sim)[0]["travelM"], 6)
        self.assertEqual(road.windows(drive)[8][0], 16000)
        sim.advance(60000)
        self.assertEqual(replay(sim)[0]["cleared"], 1)

        # Same total driving time, but a uniform speed exceeds the cap in the middle.
        car = sim.cars["v"]
        car.history[car.history.index(drive)] = replace(drive, timing=())
        with self.assertRaisesRegex(ValueError, "行驶速度超过上限"):
            replay(sim)

    def test_vehicle_speeds_change_assignment_and_route(self):
        road = with_zones(
            floor(
                {"P": (0, 0), "D": (12, 0), "E": (18, 0), "Y": (6, 4), "F": (-5, 0)},
                [("F", "P"), ("P", "D"), ("P", "Y"), ("Y", "D"), ("D", "E")], ["P", "D"],
            ),
            [SpeedZone(box(4, -1, 8, 1), 0.2, 0.2)],
        )
        slow = DriveSpeeds(loaded_forward=0.15)
        self.assertEqual(road.routes("P", 0, "D", True)[0][1].dst, "Y")
        self.assertEqual(road.routes("P", 0, "D", True, speeds=slow)[0][1].dst, "D")
        sim = Dispatch(road, [
            {**vehicle("near", "P"), "speedsMps": {"loaded_forward": 0.15}},
            vehicle("far", "F"),
        ])
        job = sim.submit(order())
        sim.advance(0)
        self.assertEqual(job.vehicle, "far")

    def test_smap_adapter_reverse_edge_and_optional_areas(self):
        def pos(x, y=0):
            return {"x": x, "y": y}

        data = {
            "advancedPointList": [
                {"instanceName": name, "className": "ActionPoint", "pos": pos(x)}
                for name, x in (("P", 0), ("D", 12))
            ],
            "advancedCurveList": [{
                "startPos": {"instanceName": "P"}, "endPos": {"instanceName": "D"},
                "controlPos1": pos(4), "controlPos2": pos(8),
                "property": [{"key": "direction", "int32Value": 1}],
            }],
            "binLocationsList": [],
        }
        def zone(kind, left, right, properties):
            return {
                "className": kind, "instanceName": kind,
                "posGroup": [pos(left, -1), pos(right, -1), pos(right, 1), pos(left, 1)],
                "property": properties,
            }

        with TemporaryDirectory() as folder:
            path = Path(folder) / "other.smap"
            path.write_text(json.dumps(data), encoding="utf-8")
            road = Warehouse.load(path)
            edge = road.edges["P", "D"]
            self.assertEqual((edge.time(False), edge.time(True)), (12000, 15000))
            data["advancedAreaList"] = [
                zone("SafeSpeedLimitArea", 0, 6, [{"key": "MaxSpeed", "stringValue": "0.5 m/s"}]),
                zone("AdvancedArea", 6, 12, [{"key": "maxspeed", "doubleValue": 0.75}]),
            ]
            path.write_text(json.dumps(data), encoding="utf-8")
            edge = Warehouse.load(path).edges["P", "D"]
            self.assertEqual((edge.time(False), edge.time(True)), (20000, 20000))
            self.assertEqual(edge.time(True, DriveSpeeds(loaded_reverse=0.25)), 48000)

    def test_curve_enters_zone_twice_with_both_endpoints_outside(self):
        controls = (0j, 4j, 4+4j, 4+0j)
        points = [bezier(controls, i / 32) for i in range(33)]
        length = sum(abs(b-a) for a, b in zip(points, points[1:]))
        edge = Edge("a", "b", controls, length, math.pi/2, -math.pi/2, False)
        road = Warehouse(
            {"a": controls[0], "b": controls[-1]}, {"a": edge.entry, "b": edge.exit},
            set(), {}, [edge], speed_zones=[SpeedZone(box(-1, 1, 5, 2), 0.4, 0.3)],
        )
        compiled = road.edges["a", "b"]
        self.assertEqual([empty for _, empty, _ in compiled.speed_sections],
                         [math.inf, 0.4, math.inf, 0.4, math.inf])
        self.assertGreater(compiled.time(False), edge.time(False))
