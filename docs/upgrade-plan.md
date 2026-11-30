# roboharness 升级计划：从「变更契约」到「能力契约 + 变更契约」

> **来源**：这份计划写在 roboharness 的评估阶段，随后被实现为 `roboharness_evo` 的第一个版本。
> 保留下来的原因是它记录了**为什么这样分层**——哪些假设被击穿、每一层替代什么。
> 代码里已经落地的部分见项目根目录的 `README.md`；没落地的（如 `body/probe.py`）在那里也标了。

**依据**：[`hardware-assumption-audit.md`](hardware-assumption-audit.md)（八条硬件假设的代码级核对）
**参考本体**：`dofbot_grasp`（已在本体上完成辨识→调优→验证闭环，真机抓取成功）

---

## 0. 设计原则

1. **能力先于变更。** 在问"这次改动有没有让它变坏"之前，先问"它能不能做到"。
   前者依赖后者成立，否则契约只是在比较两次失败。
2. **阈值来自本体，不来自人手。** 人的职责是写"要什么"，机器人的职责是提供"容差是多少"。
3. **不可观测的断言必须被拒绝，而不是被代理指标顶替。**
   本次的教训：指尖高度顶替了"抓住了"，报出一片假阳性。
4. **不抹平差异，把差异写成数据。** `description_error` 与 `sensors` 是这次缺的两个字段。

---

## 1. 架构：在现有链路前面插一层

```
现在
  [受祝福基线] → [变更契约 + 固定阈值] → [证明包] → [人审]

升级后
  ① [Body Profile]         roboharness body probe     → body_profile.json
  ② [Capability Report]    roboharness capability     → capability_report.json
         │ infeasible → 停止，报告"缺什么"（并给出可行域图）
         ▼ feasible + derived parameters
  ③ [N 次执行]             同一协议，仿真或真机后端
  ④ [分布判定]             rate + CI，不是单次比较
  ⑤ [变更契约 + 派生阈值]   现有断言体系，阈值改为引用 profile
  ⑥ [证明包]               增加 body/capability/ledger 三份证据
```

**关键点：①②③ 是新增的闸门，且 ① 的产物是 ② 的输入、② 的产物是 ④ 的输入。**
任何一步缺失，后面的 PASS 都不成立。

---

## 2. 数据模型（新增四个一等公民）

### 2.1 `BodyProfile` — 本体的自述

```python
@dataclass(frozen=True)
class BodyProfile:
    id: str
    dof: int
    # 描述来源与"模型错了多少" —— 本次最缺的字段
    description_source: Literal["datasheet", "measured", "mixed"]
    description_error: dict[str, float]  # {"finger_length_mm": -45.0, "palm_overlap": 1.0}
    # 精度与动态
    repeatability_mm: float  # 10-20
    static_error_deg: dict[str, float]  # {"j2": 1.4}
    settle_s: float  # 1.8
    # 执行器语义（本次烧掉六轮结果的地方）
    actuators: dict[
        str, ActuatorSpec
    ]  # gripper: {open:20, closed:140, linkage:true, shortens_when_open:true}
    # 传感可用性（不是"有没有"，是"能不能支撑某个断言"）
    sensors: dict[str, SensorSpec]  # jaw_travel: observable; grasp_vision: unobservable(reason=...)
    # 几何
    reach_profile: list[ReachSample]  # [{height_m, max_radius_m}]，不是单一数字
    cameras: list[CameraProfile]  # intrinsics + extrinsics + fov + offset_from_tool
```

### 2.2 `CapabilityReport` — 这台本体能不能做这件事

```python
@dataclass(frozen=True)
class CapabilityReport:
    task: str
    feasible: bool
    infeasible_reason: str | None  # "pre-grasp z=65mm outside reach; grasp z=10mm inside"
    regions: dict[str, Any]  # {"see": mask, "reach": mask, "both": mask, "window_mm": 70}
    derived_parameters: dict[
        str, float
    ]  # {"grasp_height_bias_m": 0.020, "observe_radius_m": 0.141}
    evidence_frames: list[str]  # 可行域图落盘
```

### 2.3 `ObservabilityClaim` — 断言的前置条件

```python
@dataclass(frozen=True)
class ObservabilityClaim:
    claim: str  # "the cube is held"
    candidates: list[SignalSpec]  # [{name, observable, sufficient, why}]
    selected: str  # "jaw_travel"
    rejected: list[str]  # ["grasp_vision: unobservable", "fingertip_height: false positive"]
```

### 2.4 `DistributionVerdict` — 单次比较的替代

```python
@dataclass(frozen=True)
class DistributionVerdict:
    metric: str
    n_trials: int
    successes: int
    rate: float
    ci_low: float
    ci_high: float  # Wilson 区间
    threshold: float
    verdict: Verdict  # PASS / DEGRADED / FAIL / UNASSESSABLE
```

---

## 3. 对现有类型的改动（最小侵入）

| 现有 | 改成 | 为什么 |
|---|---|---|
| `SimulatorBackend`（`core/harness.py:15`：`step`/`save_state`/`restore_state`） | 拆成 `DeviceBackend`（`connect/read_state/command/capture/reset`）+ `SimulatorBackend(DeviceBackend)`（加 `save/restore`） | **当前协议是仿真形状**，真机无法实现 `restore_state` |
| `Verdict`（PASS/DEGRADED/FAIL） | 增加 `INFEASIBLE`、`UNASSESSABLE` | "做不到"与"没测到"必须能和"失败"区分 |
| `MetricAssertion.threshold: float` | `threshold: Threshold`，`Threshold = Fixed(v) | Derived(fn) | Rate(min_rate, n)` | 阈值来自本体，判定来自分布 |
| `TaskPhase{name, description, cameras}` | 增加 `preconditions: list[str]`、`claims: list[ObservabilityClaim]` | 阶段要声明"我做成的论断"与"支撑它的信号" |
| `contract.json` | 增加 `body_ref`、`capability_ref`、`derived_thresholds` | 证明包必须能回溯到本体与能力判定 |
| `require_user_blessing_for_new_baseline` | 基线增加 `valid_within: capability_envelope` | 基线只在能力包络内有效 |

---

## 4. 新增模块布局

```
src/roboharness/body/
    profile.py        BodyProfile / CameraProfile / ActuatorSpec / ReachSample
    probe.py          每字段一条测量程序 + 验收判据（bring-up）
    capability.py     assess(task, body, plan) → CapabilityReport
    observability.py  claim → candidates → selected / rejected
src/roboharness/evaluate/
    distribution.py   Wilson CI、rate verdict
    threshold.py      Fixed / Derived / Rate
src/roboharness/backends/
    serial_bus.py     DeviceBackend 的真机实现（时序规则内置）
    device.py         设备侧通用工具（settle、guard、read-back）
src/roboharness/sim2real/
    ledger.py         固定姿态网格 → 失配台账（分类：fov / orientation / geometry / actuator）
src/roboharness/contract/
    capability_contract.py   capability_report.json 的生成与校验
```

---

## 5. 闸门顺序（CLI）

```bash
roboharness body probe  --device /dev/ttyUSB0      # → body_profile.json（可人工复核每一条）
roboharness capability  --task grasp --body body_profile.json
                                                    # → capability_report.json（不可行则退出码 2）
roboharness run         --trials 20 --backend sim|real
roboharness evaluate    --contract contract.json    # → 分布判定 + 现有断言
roboharness pack        --out proof/                # → 含 body / capability / ledger 的证明包
```

**退出码语义必须区分**：`0` 通过、`1` 失败、`2` 不可行、`3` 无法评估。
现在只有 0/1，把"做不到"和"做失败了"混成一个。

---

## 6. 分期与验收（每项都可测）

### P1 — 类型与判定语义（1 周级，无新硬件）

- 新增 `Verdict.INFEASIBLE` / `UNASSESSABLE`，`Threshold` 三态
- `MetricAssertion` 接受 `Threshold`
- **验收**：把 `dofbot_grasp` 的 A 类六项（比例 vs 角度、q/−q、坐标系、RGB/BGR、单点/批量、深度符号）迁入后，**任一重现时必抛错**；CI 增加"静默钳制"扫描

### P2 — 证据按阶段采样 + 全程录制（1 周级）

- `harness.sample(metric, at=phase)`；`record(from_t0=True)`
- 录像进入证明包（现在只有图像）
- **验收**：一次失败的运行必定产出 10 fps 带阶段标签的录像；证明包内含视频；
  用 dofbot_grasp 的"夹着方块跑去 park"场景回归——数值全绿但录像可见，harness 应报 `DEGRADED` 并挂出该帧

### P3 — 可观测性（2 周级）

- `ObservabilityClaim` + 运行前校验
- **验收**：对"抓取是否成功"给出三候选表（相机/指尖/夹爪），缺可观测信号时 `UNASSESSABLE` 而不是 PASS；
  dofbot_grasp 的假阳性案例必须被拦下

### P4 — 能力契约（3–4 周级，关键一步）

- `BodyProfile` + `probe` + `capability.assess`
- **验收**：对 dofbot_grasp 复现两个已知结论——
  ① 观察窗 **70 mm**；② 165 mm 处"抓取可达、预抓取不可达"必须被判为**局部不可行**并给出替代高度；
  换一个不同 DOF/夹爪/相机的本体，**只写 profile + probe** 即可跑通全链路

### P5 — 真机后端与失配台账（3–4 周级）

- `DeviceBackend` 真机实现（时序规则内置：guard 窗口、settle 轮询、首帧陈旧）
- `sim2real/ledger` 固定姿态网格对比
- **验收**：同一 `grasp_task` 在仿真与真机上以**同一契约**运行；
  台账能自动列出本次人工发现的 B1（视场）、B2（朝向）、B3（几何）三类失配

---

## 7. 风险与取舍

| 风险 | 取舍 |
|---|---|
| `probe` 需要人在场（换夹具、放标定板） | 接受。一次 bring-up 换掉每次重调，本次实战证明这个交换划算 |
| 能力契约可能算出"不可行"，让 demo 变少 | 这正是目的。**不可行是可交付的结论**，比一个跑不通的 PASS 有价值 |
| 真机后端带来不确定性与安全责任 | 限制在"低速 + 力很小 + 人工在场"的类；不追求工业级 |
| 派生阈值可能过松（重复性差 → 容差大 → 什么都过） | 容差取 `min(机械容差, k×重复性)`，并把 `k` 写进报告供人审 |
| 与现有 G1 demo 的兼容 | `SimulatorBackend` 继承 `DeviceBackend`，现有后端加一个 `step` 适配即可 |

---

## 8. 与本次实战的对照（这份计划要能复现的东西）

| 本次人工做了什么 | 升级后由谁做 |
|---|---|
| 量视场、量相机安装、发现滚转 180° | P4 `probe` |
| 量可达半径、发现 165 mm 处下垂 | P4 `probe` + `assess` |
| 发现"手指张开时更短" | P4 `probe`（actuator.linkage） |
| 用夹爪行程代替视觉验证 | P3 `ObservabilityClaim` |
| 十种子统计成功率 | P1 `DistributionVerdict` |
| 靠录像发现"夹着方块去 park" | P2 全程录制入包 |
| 把真机脚本手写一遍 | P5 `DeviceBackend` |

**这七项里，P4 的三项是本次最贵的成本**（占了会话的大半），也正好是 harness 现在完全没有的一层。
