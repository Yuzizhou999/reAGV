# reAGV 开发与运行说明

本项目面向 JXYG-2L 仓储仿真。默认场景的 4 台空叉车从 PP20251、CP25093、AP24852、PP25102 出发，16 个指定托盘分七批到达。调度器直接读取原始 SMAP，按连续时间执行派单、优先级继承、取货、送货和工位清空。

## 运行与验收

在项目根目录使用 Python 3.10 或更高版本。

```powershell
python -m pip install -r requirements.txt
python -B -m reagv --html outputs/four-forks-replay.html
python -B -m reagv --output run.json
python -B -m reagv --until-ms 20000 --output at-20s.json --trace
python -B -m unittest discover -s tests -v
```

`--scenario` 可指定场景文件。默认用例是 [scenarios/four-forks.json](scenarios/four-forks.json)。输出包含车辆位置、订单状态、托盘位置、停车区间和调度事件。`--trace` 额外保存已开始动作的起点、终点、车头朝向和预定结束时间。CLI 会在输出前独立回放轨迹，核对每个托盘的取送顺序以及车辆、工位和关闭区间的占用。

### 查看四车轨迹

用浏览器打开 [四车轨迹回放](outputs/four-forks-replay.html)。`--html` 可单独使用，生成的文件内含地图、轨迹和播放控件，可离线打开或复制到其他电脑。

- **看前方路线**。初始画面从仿真零时刻查看全车与接下来 20 秒的路线。实线来自当时已下发的动作，虚线来自当前任务在完整回放中随后实际执行的动作。可切换到未来 5 秒或「仅已下发」。路段箭头显示通行方向，叉车的两根货叉指向车头。点「节点名称」可查看节点编号，放大可看密集节点。
- **看分段扫掠**。半透明区域按每条有向边和每次原地转向分别绘制。区段交接处有短线，所选车辆的当前段用更深的颜色。地图下方显示该段的起止节点和估算面积，车辆等待时显示下一段。
- **查预留范围**。选中车后，「预留包络」用斜纹画出显示窗口中已下发动作的完整空间包络。长路段的占用按子段时间分批释放，停车原因中会显示冲突子段的时间窗。半透明区域展示从当前时刻起的车身扫掠。
- **查停车**。切到「停车」时默认打开最长的一次。点停车记录或时间线上的琥珀色区段，可放大现场，查看等待车、调度记录中的占用方、相关节点或路段，以及托盘当时的位置。「回看前 5 秒」从接近停车点时开始播放。
- **看任务后停靠**。时间线用斜纹标记空车回泊段。地图用「停」「充」标记停车点和充电点，车辆详情显示分配的待命点和回泊受阻原因。点「跳到结束」可查看最终停靠位置。
- **看搬运过程**。点车标查看该车当前动作，在「任务」页签可跳到所选订单的到单、取货、卸货或离站时刻。点击或拖动车辆时间线可定位到对应时刻，左右方向键微调 1 秒，按住 Shift 可移动 10 秒。
- **导出部分回放**。`--until-ms 20000 --html outputs/at-20s.html` 播放到第 20 秒，地图仍可展示截至那一刻已经下发的后续动作。交付和回泊全部完成时，回放截到最后一辆车停靠，省去后续待命时间。

## 在线接入

```python
import json
from pathlib import Path
from reagv import Dispatch, Warehouse

case = json.loads(Path("scenarios/four-forks.json").read_bytes())
sim = Dispatch(Warehouse.load("JXYG-2L.smap"), case["vehicles"])
for order in case["tasks"][:4]:
    sim.submit(order)
sim.advance(20000)
for order in case["tasks"][4:]:
    sim.submit(order)
sim.advance(20000)
print(sim.snapshot()["tasks"])
```

- `submit` 接收任务 ID、托盘 ID、取放货位和可选的到单时间。省略到单时间时使用当前时钟。货位名称由地图映射到装卸工位，也可直接给 `pickupNodeId` 和 `dropoffNodeId`。
- `advance(t)` 执行截至第 `t` 毫秒的订单和车辆事件。同一时刻提交多单后，再调用一次 `advance(t)` 即可一起派单。`snapshot()` 返回已经到达的订单。
- `close(resource, start_ms, end_ms, reason)` 登记临时关闭。资源写成 `edge:起点>终点`、`station:工位` 或 `node:节点`。节点关闭限制进入，允许驻车和驶出。新关闭与已承诺动作重叠时，返回能够生效的起始时间。场景也可用 `closures` 数组预置，字段为 `resource`、`startMs`、`endMs`、`reason`。
- 订单状态为 `pending`、`in_progress`、`blocked`、`completed`。阻塞记录包含原因、资源、占用车辆和已知释放时间。`payloadAt` 在取货前指向货位节点，载货时指向车辆及其节点或有向边，卸货后指向放货位。时间均为仿真毫秒。
- 车辆快照用 `standbyStatus`、`standbyNode` 和 `standbyReason` 报告回泊和停靠。已下发的转向和行驶段执行完后，空车优先接新单。返程里程记入 `standbyTravelM`，也计入总里程。

## 算法与修改入口

| 模块 | 职责 |
| --- | --- |
| [dispatch.py](reagv/dispatch.py) | 事件时钟、动态到单、空车与订单匹配、车辆和托盘状态 |
| [pibt.py](reagv/pibt.py) | 候选动作、停车代价、优先级继承、回溯、持续受阻时的绕行 |
| [traffic.py](reagv/traffic.py) | 半开时间区间、占用冲突、动作组的最早可行出发时间 |
| [warehouse.py](reagv/warehouse.py) | 有向地图、带车头朝向的反向 Dijkstra、行驶与旋转覆盖的空间 |
| [replay.py](reagv/replay.py) | 独立回放和统计，覆盖动作间空档、停放车身和离站边界 |
| [viewer.py](reagv/viewer.py) 与 [viewer_assets](reagv/viewer_assets) | 导出离线 HTML、沿原地图曲线回放车辆、联动任务与停车时间线 |

导航点允许临时等待和让行。PIBT 比较预计行程时间、等待时间和新增停车代价。当前车辆需要另一辆车让行时，递归尝试移动占用者，整组动作成功后一起提交。装卸和当前行驶动作一经确认便保留。持续受阻或反复经过相同节点时，提高绕行意愿并记录 `recovery`。无可行让行位置时，保留车辆占位和托盘状态。

后车靠近同向慢车时可在下发前降低下一段速度，减少在节点反复停车。进入中间节点前会检查停下后是否与相邻车辆互相封死出口。等待关系形成环时，立即对环内车辆放宽一轮绕行成本限制，候选动作仍走相同的占用检查。

卸货与驶离预订为一组动作。卸货结束设置 `deliveredMs`；整车通过出口并离开放货位的车身范围后设置 `clearedMs`，车辆才开始下一单。

没有可接订单时，空车按预计空载行驶时间选择一个可达、未分配的待命点。停车点优先，充电点作为后备点位。JXYG-2L 的两个 `ParkPoint` 和地图明确标记 `parkAllowed` 的 AP24846、AP24852 可停车。`ChargePoint` 可作为待命点，仿真按点位占用建模。放货和取货工位在订单使用期间退出待命候选。回泊与搬运共用冲突检查，遇到临时阻塞时显示原因并在后续调度事件重试。

## 仿真参数与回归

默认车身为 2 × 1 米。按弧长估算行驶时间，前进名义速度空载 1.5、载货 1.0 米/秒，倒行分别为 1.0、0.8 米/秒，转向为 90 度/秒。直路使用车身扫过的区域，转向覆盖整个转角，曲线使用保守包络。超过 6 米的边按约 0.75 米的子段校验时间和车身包络。短边、装卸和工位离站规则仍按动作占用。上述速度和默认 2 秒的新增停车代价是仿真假设，实车使用前需标定。每次装、卸默认各 5 秒，可按订单设置 `pickupServiceMs`、`dropoffServiceMs`。

场景 `settings` 可覆盖 `stop_cost_ms`、`review_ms`（默认 5000）、`lookahead_ms`（默认 500）、`recovery_ms`（默认 20000）。车辆到达前可确认下一段，临时冲突消失时按事件立即重算。

修改通行或派单策略后，先运行回归测试，再复跑默认四车场景。检查 16 张单全部卸货并清空工位、4 辆车全部回泊、资源重叠为零。T09 和 T10 共用放货节点 AP20229，T11 和 T12 共用 AP20898，T13 和 T14 共用取货节点 AP20229，T15 和 T16 共用放货节点 AP20228。连续等待合并为一次，装卸、旋转、首次出发延迟和空闲待命分别计量。
