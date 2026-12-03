import argparse
import json
from dataclasses import asdict
from pathlib import Path

from . import Dispatch, Warehouse, replay

ROOT = Path(__file__).resolve().parent.parent


def main():
    parser = argparse.ArgumentParser(description="JXYG-2L 在线叉车调度仿真")
    parser.add_argument("--map", type=Path, default=ROOT / "JXYG-2L.smap")
    parser.add_argument("--scenario", type=Path, default=ROOT / "scenarios/four-forks.json")
    parser.add_argument("--until-ms", type=int, help="在指定仿真时刻查看车辆和托盘")
    parser.add_argument("--output", type=Path, help="保存快照、指标、停车明细和调度事件")
    parser.add_argument("--trace", action="store_true", help="同时输出截至当前已开始的车辆动作")
    parser.add_argument("--html", type=Path, help="导出可离线打开的交互式轨迹回放")
    args = parser.parse_args()
    # 场景可以预先登记未来的运单，调度器按仿真时钟逐批释放。
    case = json.loads(args.scenario.read_bytes())
    road = Warehouse.load(args.map, **case.get("mapSettings", {}))
    sim = Dispatch(road, case["vehicles"], **case.get("settings", {}))
    for c in case.get("closures", []):
        sim.close(c["resource"], c["startMs"], c["endMs"], c.get("reason", "temporarily_closed"))
    for row in case["tasks"]:
        sim.submit(row)
    sim.advance(case["endTimeMs"] if args.until_ms is None else args.until_ms)
    # 从执行记录重建车辆占用和托盘状态，校验通过后再导出结果。
    metrics, stops = replay(sim)
    if args.html:
        from .viewer import write_viewer

        write_viewer(args.html, sim, metrics, stops, case, args.map.stem)
    result = {**sim.snapshot(), "metrics": metrics, "stops": stops, "events": sim.events}
    if args.trace:
        result["actions"] = {
            v.id: [asdict(s) for s in v.history if s.start <= sim.now] for v in sim.cars.values()
        }
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(metrics if args.output or args.html else result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
