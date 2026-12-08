# docs/figures —— 报告与 PPT 用的流程图 / UML

课程设计报告要用的全部图：**9 张函数流程图**（报告【详细设计】「主要函数的流程图」明文必需）
+ **4 张 UML 图**（PPT 补充建议「用专业 UML 工具有加分」）。

> **依据原则**：图的每个节点、字段、调用方向都指向具体的 `文件:符号名`。
> 文档与源码冲突时**以 `src/` 为准**——见 §五「文档与代码差异」。
> **用户区不放图**（准入规则见 [`文档导航.md`](../文档导航.md) §四）：图放 `docs/` 下，
> 报告排版时从这里取 PNG。

---

## 一、函数流程图（F1–F9）

| 编号 | 文件 | 图名 | 依据（源码符号名） | 对应报告 |
|---|---|---|---|---|
| F1 | [F1-minheap.png](F1-minheap.png) | 手写最小堆：入堆 / 出堆 / 上浮 / 下沉 | `src/core/MinHeap.h:MinHeap`；`src/core/MinHeap.cpp:MinHeap::push`/`popMin`/`siftUp`/`siftDown`/`swapEntries` | 【详细设计】最短路的手写堆 |
| F2 | [F2-dijkstra.png](F2-dijkstra.png) | Dijkstra 单源最短路：`dist[]`/`previous[]` + 惰性删除 + 路径复原 | `src/core/Dijkstra.cpp:shortestPath`；`src/core/WeightType.h:pickWeight`；`src/core/MinHeap.cpp:push`/`popMin` | 【详细设计】 |
| F3 | [F3-greedy-weave.png](F3-greedy-weave.png) | **pair-insertion**：普通段全位置对枚举 → 逐个重放评价 → 字典序三键取最小；失败走 repair / 兜底 / 降载 | `src/core/RoutePlanner.cpp:tryInsertPair`/`replay`/`compareRoutes`/`repairRoute`/`insertNormalAll` | 【详细设计】主构造 |
| F4 | [F4-multitrip.png](F4-multitrip.png) | **单条连续路线构造**：`buildAll` 多起点（EDD / 按 A 聚簇 / 按 B 聚簇）→ 紧急段 FIFO → 普通段 pair-insertion → 两级兜底 → 降载 → 拒绝 | `src/core/RoutePlanner.cpp:buildAll`/`insertionStarts`/`buildWithOrder`/`appendUrgentAll`/`insertNormalAll`/`finalize` | 【详细设计】单条连续路线与载重约束 |
| F5 | [F5-urgent-insert.png](F5-urgent-insert.png) | **通用插单**：`insertOrder` 按订单自己的 `urgent` 分流——紧急 FIFO 尾插 / 普通 pair-insertion；装不下先降载 | `src/core/RoutePlanner.cpp:insertOrder`/`replan`/`appendUrgentAll`/`insertNormalAll`/`shortestPath`（冲突判定） | 【详细设计】动态订单插入 |
| F6 | [F6-traffic-replan.png](F6-traffic-replan.png) | 路况 → **顺序不变版重放**的增量重规划 → 不可行退回全量 | `src/gui/MainWindow.cpp:onSimulateTraffic`；`src/core/Traffic.cpp:simulateTrafficChange`/`needsReplan`；`src/core/RoutePlanner.cpp:sliceRemainder`/`replanIncremental`/`replay`/`finalize`/`replan` | 【详细设计】路况与增量重规划 |
| F7 | [F7-legs-ready-chain.png](F7-legs-ready-chain.png) | **腿与就绪链**（规格三 §1/#45）：跨簇单展开 L1/L2/L3 → `readyTime` 链（L1=发车、L2=L1 完成、L3=L2 完成）→ `--dump-plan` 的 LEG 行；含退化/降级分支 | `src/core/RoutePlanner.cpp:buildLegs`/`stationOfCluster`/`chooseLegVehicle`/`readRelayExecution`；`src/core/RoutePlanner.h:Leg`/`LegKind`；`src/main.cpp` 的 LEG 行 | 【详细设计】腿模型 |
| F8 | [F8-relay-wait-lookahead.png](F8-relay-wait-lookahead.png) | **走廊批量接力与车等货**（规格六 #60 + 规格八 #65）：跨簇单按 `(S_A,S_B)` 分组 ⇒ `CorridorBatch`；一条走廊的 L2 只插一次（整组同站取走/卸入）；三遍扫描 `relayTripStage1..4`（L2 → L1 锚定 → L3 锚定 → 收口复核）+ `relayConvergeTrips` 站时刻定点收敛；`replay` 的「车等货」等待与 `homeWait` 主场待命豁免；含不更差兜底/职责降级 | `src/core/RoutePlanner.cpp:applyRelayLayer`/`relayLayerOnce`/`relayTripStage1..4`/`relayConvergeTrips`/`buildRelayOnwardSpecs`/`replay`/`relayChainConsistent`/`buildTransitLedger`；`src/core/RoutePlanner.h:kLookaheadWindowMin` | 【详细设计】走廊批量接力与前瞻窗口 |
| F9 | [F9-custody-repair.png](F9-custody-repair.png) | **custody 修复与审计**（规格三/#49）：封路/路况打断接力链 → `repairCustodyBreaks` 用新图重跑该单三段接力 → 自洽复核 → 拒绝兜底；另一条是只读口径 `auditCustody`（4 类缺口） | `src/core/RoutePlanner.cpp:repairCustodyBreaks`/`unpairedUnloadOrders`/`rescheduleFleet::accept`/`auditCustody`；`src/core/RoutePlanner.h:CustodyReport`/`CustodyGap` | 【详细设计】custody 守恒 |

## 二、UML 图（U1–U4）

| 编号 | 文件 | 图名 | 依据 | 对应报告 |
|---|---|---|---|---|
| U1 | [U1-core-classes.png](U1-core-classes.png) | core 层类图：领域类型 / 图与堆 / 规划结果 / **腿与转运账本（Leg/LegKind/TransitLeg/FleetPlan）/ custody（CustodyGap/CustodyReport）/ 断路（ReachScope/SlowIsolationViolation）/ 归位字段（RoutePlan.homeNodeId/homed/homing*）** / 路况事件 / 配置随机 / io | 各 `src/core/*.h` 与 `src/io/*.h`（`.mmd` 顶部注释逐条列出文件名:符号名；2026-12-08 #67 按规格四～八补 ReachScope/SlowIsolationViolation/归位字段与 reachScopeOf/reachAllowsEdge/auditSlowIsolation/homeNodeOf/applyIdleHoming） | 【数据结构设计】+【详细设计】 |
| U2 | [U2-gui-io-classes.png](U2-gui-io-classes.png) | gui 层 + io 层类图：`MainWindow`（每车一份 `VehicleRuntime`、`transitLedger_`、`rightTabs_` 三页 / `bottomTabs_` 一页）/`VehicleState`/`TransitLedgerEntry`/`GraphScene`（**#50：`setFleetRoutes(fastFlags)` / `setVehicleMarks` / `roleColor`；#54：`roadClassOf` 三档道路分级**）/`NodeItem`/`EdgeItem`（`RoadClass`）+ 配置链 | `src/gui/*.h`、`src/io/*.h`、`src/core/Config.h`、`src/core/RoutePlanner.h` | 【数据结构设计】模块结构 |
| U3 | [U3-seq-startup.png](U3-seq-startup.png) | 时序图：启动 → 加载配置 → 首次车队规划（`replanFleet` → `planFleet`：聚类→固定指派→走廊批量接力→转运→汇总→账本→腿→归位，全程按 `ReachScope` 过滤）→ 画布渲染（**#50：`syncScene` 调 `setFleetRoutes` + `setVehicleMarks` 角色两色 + 车辆环；#63：每次计划替换后 `auditSlowIsolationNow`**） | `src/main.cpp`、`src/io/ConfigLoader.cpp:ConfigLoader::load`、`src/io/IniFile.cpp:IniFile::loadFromFile`、`src/gui/MainWindow.cpp`（构造 / `replanFleet` / `afterVehiclePlanReplaced` / `auditSlowIsolationNow` / `syncScene` / `canvasTargetRoutes`）、`src/gui/GraphScene.cpp:build`/`setFleetRoutes`/`setVehicleMarks`、`src/core/RoutePlanner.cpp:planFleet`/`reachScopesOf`/`applyIdleHoming`、`src/core/RoutePlanner.h:fastVehicleFlags` | 【详细设计】 |
| U4 | [U4-seq-traffic-replan.png](U4-seq-traffic-replan.png) | 时序图：路况触发 → 增量重规划 → 界面刷新 | 同 F6 的符号名 + `src/core/LogisticsGraph.cpp:updateEdgeTime` | 【详细设计】 |

**U1/U2 两条读法（评审常问）**：

1. `Dijkstra` / `RoutePlanner` / `Traffic` / `SimEvent` / `GraphEdit` 画成 `«utility»`，
   **因为它们不是类**——源码里是 `logistics` 命名空间下的自由函数，不存在 `class RoutePlanner`。
2. `tryInsertPair` / `replay` / `repairRoute` / `buildAll` / `insertionStarts` / `finalize` 在
   `RoutePlanner.cpp` 的匿名命名空间里、无头文件声明，所以 U1 只列头文件里的公开 API；
   这几个内部函数看 F3–F6。（旧图里的 `weave`/`multiTripPlanImpl`/`replanOneTrip`/`appendLeg`/`flatten`
   已随规格一删除，`grep` 0 命中。）
3. `VehicleState` 是 `MainWindow` 的嵌套 struct，不是独立顶层类；它是**物理事实唯一权威来源**，
   重规划只读它作输入，绝不改写（`plan_` 只描述"接下来怎么走"）。

## 三、文件格式与「谁权威」

- **`.mmd` 是真相源，`.png` 是它的渲染产物。** 要改图，改 `src/*.mmd` 后重跑 `docs/figures/src/render.sh`，
  连 PNG 一起提交；不要直接改 PNG（改不了，也查不出 diff）。
- **本机可重渲（2026-11-24 实测）**：`render.sh` 存在且可用——它经 `npx @mermaid-js/mermaid-cli@11`
  调用 mermaid（不需要全局装 `mmdc`），依赖 `chrome-headless-shell`（已缓存在 `~/.cache/puppeteer/`）。
  本轮 F3/F4/F5/F6/U1/U2/U3/U4 的 `.mmd` 更新后**已重渲 PNG**；F1/F2 未改动，PNG 保持原样。
- `.mmd` 是纯文本、可 `git diff`，改图不用重画；PNG 宽 1600px、白底，报告可直接插图。
- 选 mermaid 而非 StarUML / PlantUML 的理由：源文件是纯文本，便于版本管理与评审；
  PNG 满足报告插图需求；若后续要更"专业"的 UML 记号，可从 `.mmd` 快速迁移到 PlantUML。
- **引用这些图时沿用「文件名:符号名」，不要用行号。** 本批图 2026-10-18 收编时就是因
  `F1` 写了 `MinHeap.cpp:44` / `:57` 而返工——那两行实际落在 `siftDown` 内部
  （`MinHeap::siftUp` 与 `siftDown` 各自是完整函数）。行号会漂，符号名不会。

## 四、重新渲染

```bash
bash docs/figures/src/render.sh          # 全量重渲 13 张 → docs/figures/*.png
```

依赖：`npx`（随 Node.js）+ `chrome-headless-shell`。本机首次使用前装一次：

```bash
npx -y puppeteer browsers install chrome-headless-shell
```

脚本会在 `~/.cache/puppeteer/` 下自动查找；找不到会给出上面这条可操作提示并退出（不静默失败）。
渲染参数固定为 `-w 1600 -b white`，因此同一份 `.mmd` 在不同机器上应得到同一张 PNG
（本机实测：重渲 U3 与仓库内 PNG 字节数一致）。

### GUI 截图（`docs/screenshots/`，2026-12-08 #67 重渲）

三张均为 **1360×900 无头离屏渲染**（不需要显示器）：

```bash
cd build
QT_QPA_PLATFORM=offscreen ./app --render ../docs/screenshots/gui-network.png --plan distance --width 1360 --height 900
QT_QPA_PLATFORM=offscreen ./app --render-window ../docs/screenshots/gui-window.png --width 1360 --height 900
QT_QPA_PLATFORM=offscreen ./app --demo 3 --render-window ../docs/screenshots/gui-demo.png --export-log /tmp/demo.log --width 1360 --height 900
```

- `gui-network`：距离策略的图形场景（整条路线 + 角色两色 + 起点环；高速墨蓝粗双线 / 国道土黄虚线 / 城内浅灰细线）。
- `gui-window`：完整窗口——两个 dock（右侧「信息」三页：车辆 / 订单 / 中转与配送网；底部「日志」一页），车辆一车一行表，慢车出生 T01/T02/T03、V04 显示「原地待命」，状态栏软件内时间 08:00。
- `gui-demo`：`--demo 3` 封路后的复调度形态（受影响车集合、升级链播报、剩余路线未被封闭道路影响）。
- 单独 `--demo N` 在无头环境会进入交互事件循环并挂死，必须配 `--render-window`。

## 五、文档与代码差异（**2026-12-08 #67 重核：原四条已全部消解；F8/U1/U2/U3 已按规格四～八改写并重渲，F7 核对后仍准确未改，无新增差异**）

本节原先列了 4 处「`docs/设计.md` 滞后于源码」的地方。规格一实施（#32–#37）+ 本轮文档同步（#38）后，**四处都已对齐**：

| # | 原差异 | 现状 |
| --- | --- | --- |
| 1 | 设计 §5.6 仍保留 `stock[t]` / 「枢纽 = 中转站」分支 | **已消解**：§5.6 整节退役为「单条连续路线构造概述」；F4 按新构造画 |
| 2 | 设计 §5.5/§5.6 不变量表写「中转站暂存 ≥0 / 期末 ==0」但语义是缓冲库存 | **已消解**：现行不变量是**降载暂存**守恒（Σ卸入 − Σ取回、期末 0、全局一堆锁站），见设计 §4.6；U1 按 `OffloadLeg`/`StashState` 画 |
| 3 | 设计 §5.3 未提 A/B 取优、penalty 一票否决、车上缓冲就地满足 | **已消解（机制本身退役）**：D23 缓冲库存整体删除；现行是通用插单 + FIFO 硬优先 + 降载最后手段（设计 §5.3），F5 按此画 |
| 4 | 设计 §5.7「只适用于单趟」vs 逐趟增量 | **已消解**：趟结构不存在；增量改为**顺序不变版重放**（规格二 §10 裁定 1 / ADR 0007），设计 §5.7 与 F6/U4 同口径 |

> **仍需注意的历史件**（不是差异，是历史）：`docs/中转站策略分析.md`、`docs/records/specs/transit-urgent-buffer.md`、
> `docs/records/decisions/transit-stock-full-load.md`、`docs/records/decisions/probes/`、`docs/archive/设计-交接.md`
> 都含「趟 / 满载出仓 / 缓冲库存」叙事——**保留原文作历史**，别当现状引用。

## 六、事实与口径

- 所有图的事实取自 `src/` 与 [`docs/设计.md`](../设计.md) §4/§5/§6，未新编。
- 图里的数字（30 节点 / 100 有向边 / 25 订单：13 簇内 + 12 跨簇 / **456kg 总需求** / 四车 V01 400kg·1.00·1.50 出生 W01 + V02–V04 160kg·1.25·0.80 出生 T01/T02/T03，全部 08:00 /
  事件等级派生权重 **27:3:9:1** / 事件刻 15min）均来自 `config/default.ini` 与当前源码，
  属**已提交基线**口径（HEAD `f53e540`，2026-12-08 实测）。
- **四个口径不许混**（2026-12-08 实测，规格八 #65 之后）：`ctest` **目标数 17**（`ctest -N` 为准）、9 个二进制**自报合计 3894 项**、`cli_plan_summary` **809 项** + `cli_demo_transfer` **25 项**、`--self-check-actions` **129 条 OK**（`AGENTS.md` §3 原记 126，规格八 #65 后实跑为 129，以本票实测为准）。
- 图不是功能清单：每张图都落在「结构怎么支撑调度决策」上——堆支撑「取最小」、
  前驱数组支撑路径复原、`CostMatrix` 支撑 O(1) leg 查询、`stops` 动作集支撑状态转移与顺序不变版重放、
  `TrafficReport` 支撑「要不要重算」的判定。
- 结构侧的完整依据（为什么选这个结构、代价多大、没有它得自己写什么）见
  [`docs/数据结构地图.md`](../数据结构地图.md)；本目录只放图本身。