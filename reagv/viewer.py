"""Export an audited simulation as a self-contained, offline trajectory replay."""

import json
from dataclasses import asdict
from pathlib import Path

from shapely.geometry.polygon import orient

from .warehouse import HALF_LENGTH_M, HALF_WIDTH_M

ASSETS = Path(__file__).with_name("viewer_assets")


def build_payload(sim, metrics, stops, case, map_name):
    road = sim.road
    # Use the original Bézier controls, including reverse-travel curves.
    nodes = {n: [p.real, p.imag] for n, p in road.points.items()}
    edges = []
    for e in road.edges.values():
        _, b, c, _ = e.controls
        edges.append([e.src, e.dst, b.real, b.imag, c.real, c.imag, int(e.reverse)])

    vehicles = []
    envelopes, envelope_ids = [], {}
    for vid, car in sim.cars.items():
        start, heading = sim.starts[vid]
        reservations = []
        for a in car.history:
            if a.kind not in ("drive", "turn"):
                reservations.append(None)
                continue
            shape = road.shape(a)
            if shape not in envelope_ids:
                envelope_ids[shape] = len(envelopes)
                envelopes.append(list(orient(shape).exterior.coords))
            reservations.append(envelope_ids[shape])
        vehicles.append(
            {
                "id": vid,
                "start": start,
                "heading": heading,
                "actions": [asdict(a) for a in car.history],
                "commitments": car.commitments,
                "reservations": reservations,
            }
        )
    documents = {t["taskId"]: t for t in case["tasks"]}
    orders = []
    for t in sim.orders.values():
        if t.release > sim.now:
            continue
        doc = documents[t.id]
        orders.append(
            {
                "id": t.id,
                "pallet": t.pallet,
                "pickup": t.pickup,
                "dropoff": t.dropoff,
                "pickupBin": doc.get("pickupBin", t.pickup),
                "dropoffBin": doc.get("dropoffBin", t.dropoff),
                "car": t.vehicle,
                "release": t.release,
                "assigned": t.assigned,
                "picked": t.picked,
                "delivered": t.delivered,
                "cleared": t.cleared,
            }
        )

    end = sim.now
    parked = not road.standby_points or metrics["parkedVehicles"] == len(vehicles)
    if (
        parked
        and (orders or road.standby_points)
        and all(t.cleared is not None for t in sim.orders.values())
    ):
        last_motion = max((a.end for v in sim.cars.values() for a in v.history), default=0)
        last_park = max(
            (e["timeMs"] for e in sim.events if e.get("standbyStatus") == "parked"), default=0
        )
        end = min(end, max(metrics["lastClearMs"] or 0, last_motion, last_park))
    return {
        "map": map_name,
        "scenario": case.get("scenarioId", map_name),
        "end": end,
        "nodes": nodes,
        "edges": edges,
        "stations": sorted(road.stations),
        "standbyPoints": road.standby_points,
        "bodySize": [2 * HALF_LENGTH_M, 2 * HALF_WIDTH_M],
        "envelopes": envelopes,
        "cars": vehicles,
        "orders": orders,
        "events": sim.events,
        "stops": stops,
        "metrics": metrics,
    }


def write_viewer(path, sim, metrics, stops, case, map_name):
    data = json.dumps(
        build_payload(sim, metrics, stops, case, map_name),
        ensure_ascii=False,
        separators=(",", ":"),
        allow_nan=False,
    )
    # JSON is embedded in a script text node; map and task names are user input.
    data = data.replace("&", "\\u0026").replace("<", "\\u003c").replace(">", "\\u003e")
    html = (ASSETS / "index.html").read_text(encoding="utf-8")
    for token, file in [
        ("/* VIEWER_CSS */", "style.css"),
        ("/* PREVIEW_JS */", "preview.js"),
        ("/* MAP_JS */", "map.js"),
        ("/* VIEWER_JS */", "viewer.js"),
    ]:
        html = html.replace(token, (ASSETS / file).read_text(encoding="utf-8"))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(html.replace("/* REPLAY_DATA */", data), encoding="utf-8")
