"""Adapt SMAP fields to the road, station and motion constraints used by Warehouse."""

import json
import math
from base64 import b64decode
from cmath import phase
from itertools import pairwise
from pathlib import Path

from shapely.geometry import Polygon

from .speed import SpeedZone
from .warehouse import Edge, bezier


def _json_property(row, key):
    for prop in row.get("property", ()):
        if prop["key"] == key:
            try:
                raw = prop.get("stringValue") or b64decode(prop.get("value", ""), validate=True)
                if not isinstance(raw, (str, bytes)):
                    raise ValueError("需要 JSON 文本")
                return json.loads(raw) if raw.strip() else None
            except (TypeError, ValueError) as error:
                raise ValueError(f"{row.get('instanceName')!r} 的 {key} 配置无效") from error
    return None


def _bin_operations(row):
    tasks = _json_property(row, "binTask")
    if tasks is None:
        return None
    if not isinstance(tasks, list) or any(not isinstance(task, dict) for task in tasks):
        raise ValueError(f"货位 {row['instanceName']!r} 的 binTask 应为作业列表")
    roles = set()
    for task in tasks:
        for key, operation, role in (
            ("load", "ForkLoad", "pickup"),
            ("unload", "ForkUnload", "dropoff"),
        ):
            spec = task.get(key)
            if isinstance(spec, dict) and spec.get("operation") == operation:
                roles.add(role)
    return frozenset(roles)


def _speed_zones(areas):
    def mps(prop):
        value = prop.get("doubleValue", prop.get("stringValue", prop.get("int32Value")))
        limit = float(str(value).strip().removesuffix("m/s").strip())
        if not math.isfinite(limit) or limit <= 0:
            raise ValueError(f"限速须为有限的正数，收到 {value!r}")
        return limit

    for area in areas:
        props = {p["key"]: p for p in area.get("property", ())}
        try:
            if area["className"] == "SafeSpeedLimitArea":
                empty = loaded = mps(props["MaxSpeed"])
            elif area["className"] == "AdvancedArea" and props.keys() & {"maxspeed", "loadMaxSpeed"}:
                empty = mps(props["maxspeed"]) if "maxspeed" in props else math.inf
                loaded = mps(props["loadMaxSpeed"]) if "loadMaxSpeed" in props else empty
            else:
                continue
            polygon = Polygon([(p["x"], p["y"]) for p in area["posGroup"]])
            yield SpeedZone(polygon, empty, loaded)
        except (KeyError, ValueError, TypeError) as error:
            raise ValueError(f"无效的 SMAP 限速区域 {area.get('instanceName')!r}: {error}") from error


def read_smap(path):
    """Return standard Warehouse constructor arguments, without format-specific state."""
    data = json.loads(Path(path).read_bytes())

    def xy(p):
        return complex(p["x"], p["y"])

    no_turn_nodes, no_turn_edges = set(), set()
    points, headings, stations, free_heading, standby_points = {}, {}, set(), set(), {}
    for p in data["advancedPointList"]:
        name = p["instanceName"]
        points[name], headings[name] = xy(p["pos"]), p.get("dir", 0.0)
        if p.get("ignoreDir"):
            free_heading.add(name)
        kind = p["className"]
        if kind == "ActionPoint":
            stations.add(name)
        properties = _json_property(p, "M4define") or {}
        if properties.get("rotateNotAllowed"):
            no_turn_nodes.add(name)
        if kind == "ChargePoint":
            standby_points[name] = "charge"
        elif kind == "ParkPoint" or properties.get("parkAllowed"):
            standby_points[name] = "park"
    bins, operations = {}, {}
    for group in data.get("binLocationsList", ()):
        for row in group["binLocationList"]:
            name = row["instanceName"]
            bins[name] = row["pointName"]
            operations[name] = _bin_operations(row)
    edges = []
    for row in data["advancedCurveList"]:
        src, dst = (row[k]["instanceName"] for k in ("startPos", "endPos"))
        if (_json_property(row, "M4define") or {}).get("rotateNotAllowed"):
            no_turn_edges.add((src, dst))
        a, b, c, d = points[src], xy(row["controlPos1"]), xy(row["controlPos2"]), points[dst]
        controls = (a, b, c, d)
        samples = [bezier(controls, i / 32) for i in range(33)]
        length = sum(abs(y - x) for x, y in pairwise(samples))
        reverse = any(p["key"] == "direction" and p["int32Value"] == 1 for p in row["property"])
        # 倒行仍沿地图有向边移动，车头与行进切线相反。
        offset = math.pi if reverse else 0
        entry = phase((b - a) or (d - a)) + offset
        exit_heading = phase((d - c) or (d - a)) + offset
        edges.append(Edge(src, dst, controls, length, entry, exit_heading, reverse))
    return dict(
        points=points, headings=headings, stations=stations, bins=bins, edges=edges,
        free_heading=free_heading, bin_operations=operations, standby_points=standby_points,
        speed_zones=_speed_zones(data.get("advancedAreaList", ())),
        no_turn_nodes=no_turn_nodes, no_turn_edges=no_turn_edges,
    )
