# 对照审计：roboharness 的「硬件假设」与「不达标本体」的缺口

**审计对象**：`roboharness` v0.3.1（`repo/`）
**对照依据**：`dofbot_grasp` 的一次完整 sim2real 落地（5 轴、无夹爪编码器、无力反馈、
26.6° 单目、1.5° 静态误差、指尖重复性 10–20 mm），缺陷 29 项。
**结论先说**：**roboharness 的契约是「变更契约」，建立在一台已经能完成任务的机器人之上。
它没有「能力契约」——没有表达「这台本体做不到」的位置，也没有让本体自身的测量值进入阈值。**

---

## 1. 逐条核对：代码里写死的硬件假设

| # | roboharness 的实际做法 | 代码位置 | 它假设了什么 |
|---|---|---|---|
| H1 | **只有 MuJoCo 后端** | `backends/mujoco_meshcat.py`（唯一后端） | 机器人存在于仿真里；真机不在射程内 |
| H2 | 机器人模型来自 `robot_descriptions` / Menagerie | `examples/demos/g1/wbc_reach.py` | 模型是**准确的**（商用 URDF/MJCF） |
| H3 | 控制器是 `WbcIkController`（Pinocchio + Pink 全身 IK） | `controllers/wbc_ik.py` | 目标**在工作空间内**，且 IK 有解 |
| H4 | 断言是 `metric + operator + 固定 threshold` | `evaluate/assertions.py:19` | 阈值可以由人写死，与本体无关 |
| H5 | 任务阶段是 `TaskPhase{name, description, cameras, metadata}` | `core/protocol.py:35` | 阶段只负责**抓图**，不负责**判断能否做到** |
| H6 | 权威来自「受祝福基线」`require_user_blessing_for_new_baseline` | `contract/model.py:77` | **基线已经存在且是对的** |
| H7 | `capability` 一词在代码里的含义是 **AI 模型能力** | `core/lifecycle.py:46` | 「能力边界」谈的是 VLM 能不能审图，不是机器人能不能做 |
| H8 | demo 任务是 G1 的 reach / locomotion | `examples/demos/g1/` | 任务**明显在硬件能力之内**（商业人形） |

八条合起来是一句话：**roboharness 建模的是"agent 改代码有没有把已工作的系统改坏"，不是"这台机器能不能做这件事"。**

---

## 2. 当本体不达标时，四个假设分别怎么碎

用 dofbot_grasp 的真实缺陷对照，每一条都是本次会话里发生过的。

### A. 描述保真（对应 H2）

harness 拿到的模型是权威的。低配本体拿到的是**近似且有错**的模型：

| 模型说的 | 实测 | 后果 |
|---|---|---|
| 手指到达指尖位置 | 短 45 mm | 手指停在方块上方 |
| 手指在手掌两侧 | **穿过手掌** | 用户从录像里看出来 |
| 手指方向朝外 | **装反了** | 夹的是空气 |
| 手指等长 | **张开时更短**（连杆） | 空夹，而这是首次真机跑通的唯一障碍 |

**harness 无法发现"模型错了"，因为它没有"真机 vs 模型"的对比层。**

### B. 可行性（对应 H3）——最结构性的一条

WBC/IK 的语义是"求解"，不是"判定"。而这次遇到的是**反直觉的可行域**：

```
在 165 mm 半径处：
  抓取点 z=10 mm   → IK 可达（误差 0.2 mm）
  预抓取 z=65 mm   → IK 不可达（预测就差 22 mm）
```

**"够得到目标"和"能从上方接近"是两个不同的集合**，而流程原以为后者是前者的超集。
harness 的 phase 体系里没有位置放这个判断——它只能在跑到那一步时抛异常。

### C. 重复性与容差同量级（对应 H4/H6）

这一条**动摇了契约本身的语义**：

```
指尖重复性   10–20 mm
夹爪容差     ±10 mm
```

也就是说**同一条代码、同一个位置，成功与失败是掷硬币**。
而 `MetricAssertion` 是**单次试验对固定阈值的比较**，`_abs_delta` 对基线的比较。
在这种本体上：

- 单次 PASS 没有信息量；
- "与基线无差异"可能只说明**两次都失败了**。

需要的是**分布与成功率**，不是一次比较。

### D. 可观测性（对应 H4）

断言要读 metric。而这次的核心结论是**关键 metric 在物理上不可观测**：

| 想要的 metric | 情况 |
|---|---|
| 抓取高度处的视觉确认 | **相机看不到**（26.6° 视场、离工件 60 mm） |
| 指尖高度作为代理 | **会假阳性**：指尖升到 98 mm，方块仍在桌上 |
| 夹爪行程 | ✅ 可观测：空夹 139.66°，被挡 137.13° |

harness 没有"这个 metric 在本体上是否可观测"的概念，于是**代理指标会悄悄冒充满意指标**——
这正是"绿着但坏了"的机器版。

---

## 3. 缺的是哪一层：能力契约

现有结构：

```
[受祝福基线] → [变更契约 + 固定阈值] → [证明包] → [人审]
                  ↑ 假设本体已经满足任务
```

缺的那一层在**最前面**：

```
[本体辨识 BodyProfile]  →  [能力契约: 任务 × 本体 → 可行/不可行 + 参数]
                                        │ 不可行 → 停止，报告缺什么
                                        ▼ 可行
                          [变更契约 + 阈值由 profile 推出] → [按成功率的判定] → [人审]
```

四条具体改动：

### C1. BodyProfile 成为一等输入

```python
@dataclass(frozen=True)
class BodyProfile:
    dof: int
    description_source: str  # "datasheet" | "measured"  ← 关键区分
    description_error: dict[str, float]  # 实测 vs 模型的差（手指长度、palm 干涉）
    repeatability_mm: float  # 10-20
    static_error_deg: dict[str, float]  # {"j2": 1.4}
    settle_s: float
    actuator_semantics: dict[str, Any]  # gripper open/close、是否连杆
    sensors: dict[str, str]  # {"jaw_travel": "observable", "grasp_vision": "unobservable"}
    reach: dict[str, float]  # 分高度的半径，不只最大值
    cameras: list[CameraProfile]  # 内参 + 外参 + 视场 + 相对工具轴偏移
```

**`description_error` 是这里新增的关键字段**：它把"模型错了多少"变成一等公民。
本次如果没有这一类数据，harness 永远无法解释为什么"模型里正确的动作"在真机上失败。

### C2. 能力契约：任务 × 本体 → 可行域

```
capability = assess(task, body, plan) → {
    feasible: bool,
    evidence: {see_set, reach_set, see∩reach},
    infeasible_reason: "pre-grasp at z=65mm outside reach; grasp at z=10mm inside",
    derived_parameters: {...}            # 从 profile 推出的参数，而非人写
}
```

这一步应在**任何一次"证明包"之前**运行。本次 `见∧够 = 70 mm 窗口` 就是这个函数的输出。

### C3. 阈值由 profile 推出，而不是写死

```python
# 现在
MetricAssertion("grip_center_error_mm", "<=", 10.0)
# 应该
MetricAssertion("grip_center_error_mm", "<=", tolerance_from(body.repeatability_mm))
#   容差 = min(机械容差, k × 重复性)   —— 重复性 20 mm 时，10 mm 的断言注定是噪声
```

并把判定从**单次比较**改为**N 次试验的成功率 + 置信区间**。

### C4. 可观测性是断言的前置条件

```python
assert_observable("grasp_verified", body)  # 不可观测 → 拒绝该断言
```

本次的教训：`grasp_verified` 在真机上**只有夹爪行程可支撑**；视觉不可用、指尖高度是假阳性。
harness 必须在写断言时就拒绝不可观测的 metric，而不是跑完给一个 PASS。

### C5. 真机成为一等后端

H1 是根问题。只要协议里没有真实后端，sim2real **在架构上就不可表达**，
"仿真里过、真机上挂"必然以事故形式出现，而不是以断言形式出现。

---

## 4. 与本次实战的映射（缺口 → 这次怎么被发现的）

| 缺口 | 本次的实际发现路径 | 若 harness 有该层 |
|---|---|---|
| A 描述保真 | 用户看录像："手指穿手掌""装反了" | 失配台账直接列出 45 mm / 方向 / 干涉 |
| B 可行性 | 跑到接近阶段才抛"够不到" | 能力契约在跑之前就拒绝，并给出 70 mm 窗口 |
| C 重复性 vs 容差 | 十种子 3/10、4/10 波动 | 阈值由重复性推出，判定改为成功率 |
| D 可观测性 | 视觉验证在抓取高度失效，改用夹爪 | 断言写的时候就要求可观测性证明 |
| H1 无真机后端 | 只能手写 `run_ibvs_real.py` | 与仿真同一协议、同一契约 |

---

## 5. 一句话总结

**roboharness 回答的是「这次改动有没有变坏」；不达标本体需要的第一个回答是「它到底能不能做到」。
前者建立在一台已经会做的机器人上，后者必须建立在对这台机器人的辨识上。**

本次 `dofbot_grasp` 的价值恰在于：把后半段完整走了一遍，并证明它可以收敛——
`+20 mm` 偏置、4 mm 逐级下探、夹爪行程判定，最终真机抓取成功、保持 60 s。
这些参数**每一个都是从本体测量推出的**，而不是人调出来的。这正是缺失的那一层该自动化的东西。

配套的分层升级方案见 [`upgrade-plan.md`](upgrade-plan.md)，已在本仓库里实现的部分见根目录
`README.md` 的 Status 表。

---

## 相关文档

- 工程计划（数据模型 / 类型改动 / 模块布局 / 分期验收）：[`upgrade-plan.md`](upgrade-plan.md)
- 已实现的部分：根目录 `README.md` 的 Status 表，以及 [`why-capability-contracts.md`](why-capability-contracts.md)
