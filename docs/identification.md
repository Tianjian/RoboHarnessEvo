# 辨识自动化：为什么必须有一个「第三方视角」

## 1. 结论先说

**本体之上的传感器，无法用来辨识本体本身。**

这不是精度问题，是**可观性问题**：要测的量与被测的对象重合时，测量就失去参照。辨识需要的那个视角必须同时容纳
**本体、环境与操作对象**——本文把它叫做**第三方视角**（third-person frame）。

| 要在本体上测的东西 | 本体视角能看到吗 | 为什么 |
|---|---|---|
| 腕部相机相对工具轴的偏移 | **不能** | 相机看不见自己的安装座 |
| 夹爪手指的实际长度 / 朝向 | **不能** | 相机在手指侧面，看到的是物体不是手指 |
| 可达边界 | **不能** | 边界在工具到不了的地方，相机也到不了 |
| 模型与实体的差异 | **不能** | 参照系（模型）本身就是被怀疑的对象 |
| 抓取高度处物体是否可见 | 能，但结论是"看不见" | 26.6° 视场在 60 mm 距离上装不下方块 |

最后一行值得单独说：这不是"相机不好"，而是**在需要它的那个位姿，它必然看不见被测物**。
真机的整套验证因此换成了夹爪行程——那是**一个本体信号替代另一个本体信号**，而不是外部检视。

## 2. 三个反例，来自这个项目的实测

### 反例一：相机测不了自己的偏轴

腕部相机距工具轴 57 mm、视场 26.6°。要测这个偏移，本体视角能做的只有"看桌面"，
但**看到的是落点，落点相对**谁**？相对一个可能已经错了的工具系。

实测：仿真场景里驱动到位后把光轴投射到桌面，得到 **62 mm**（真机）/ **57 mm**（模型）。
这个数只有在一个**同时包含工具与桌面**的坐标系里才有意义——也就是外部视角。

### 反例二：手指长度测不了手指

真机的手指比模型短 45 mm、装反、还穿过手掌。这些事**没有一个能由本体相机看出**，
因为相机连同手指一起被装错。它们全部是被**监控相机 + 人眼**发现的（录像里一眼可见）。

### 反例三：可达边界测不了边界

可达域的定义是"工具到不了的地方"。本体视角站在工具上，因此**永远站在边界内侧**。
本次实测的可达剖面（10 mm 高 175 mm、65 mm 高 150 mm）是把工具**推到失败**再读回位姿得到的：
失败这件事本身就是信息，而判断"失败"需要一个外部参照（目标位置 vs 实际到达的位置）。

### 实测：同一时刻的两个视角

<p align="center">
  <img src="img/probe-frames.png" alt="the wrist view and the external view at the same grasp pose" width="640">
</p>

<p align="center"><em>同一时刻、同一个位姿。左：腕部相机——画面被手掌占满，方块不在其中。
右：外部视角——本体、桌面、方块全部在位。</em></p>

这两帧由 `tools/probe_scene.py` 输出，是 `VisibilityProbe` 的取证。判读它们的应该是
一个具备 VLM 能力的 Agent（见 §4.5）——但它要判读的东西，已经由这两帧定死了：
**本体视角在需要它的位姿上看不见被测对象，而外部视角看得见。**

### 外参从同项目的布放记录来，不重标定

真机外部相机的位姿不必重新标：dofbot-grasp 的记录里写着
「Observer is placed at (660, 280, 240) mm aimed at (80, 40, 150) mm, 41 deg vertical」——
位置 + 瞄准点就唯一确定了旋转（只剩三脚架的竖直约定）。

用它把**腕部相机量到的世界点**投到真机观测图上（`tools/observer_project.py`）：

| 点 | 世界坐标 (mm) | 投影像素 |
|---|---|---|
| tcp（伺服回读） | (−74, 154, 85) | (423, 334) |
| cube（腕部相机测得） | (−17, 169, 90) | (428, 341) |
| base | (0, 0, 0) | (276, 407) |

<p align="center">
  <img src="img/observer_projection.png" alt="recorded world points projected into the real observer photograph" width="560">
</p>

<p align="center"><em>绿色标记是投影。tcp 与方块标记正好落在夹爪夹持的那个方块上——
腕部相机量出的世界位置，与外部相机看到的位置是同一个。</em></p>

**这就是 probe 需要的 `object_pose`**：外部视角把"物体在哪"从断言变成可计算的量。
这一步没有跑任何新的真机测量，只用了项目里已有的布放记录与标定。

## 3. 第三方视角给的是什么

它给了三样本体视角拿不到的东西：

1. **共同参照系** — 本体与对象在同一帧里出现，长度、偏移、相对位姿才有定义。
2. **失败的可判读性** — "没到位"只有相对一个给定目标才能判定。
3. **对象的存在性** — 抓取是本体与对象的**关系**，只测本体永远测不出这个关系。

## 4. 实现：probe 与它的上下文

`body/probe.py` 把每个字段做成一条可执行的测量程序，而测量程序只依赖一个上下文：

```python
class ProbeContext(Protocol):
    def goto(self, x, y, z) -> tuple[float, float, float]   # 命令 + 读回实际到达
    def jaw(self, fraction) -> float                        # 命令 + 读回夹爪
    def look_point(self) -> tuple[float, float]             # 光轴落点（外部系）
    def render(self, camera: str) -> np.ndarray | None       # 任一视角的成帧
    def object_pose(self) -> tuple[float, float, float]      # 操作对象在世界系中的位置
```

关键在 `object_pose` 与 `goto` **同在世界系**：这就是第三方视角的接口化。
一个本体视角的实现可以拿到 `goto`，但拿不到有意义的 `object_pose`——接口本身就把
"必须外部检视"这件事编码进去了。

## 4.5 检视这一步，是 Agent 的判断

测量能给出数字（到达了没有、行程多少、落点在哪），但**"画面里是不是这个方块"、"夹爪是不是真的握住了"**
不是数字能回答的。这一类判断必须由一个**具备 VLM 能力的 Agent** 来做。

所以接口分成两半：

```python
class VisionAgent(Protocol):
    def find(self, image, target) -> Detection   # 是否可见、在哪、占多少
    def judge(self, image, question) -> Judgment # 是/否 + 理由
```

probe 只负责**取证**（把帧拿到、把数读回），**判断**交给 Agent，并且把判断的理由写进报告：

```python
ProbeResult(
    field_name="sensors.grasp_vision",
    value=SensorSpec(observable=False, sufficient=False, why="..."),
    evidence={
        "visible": {"wrist_cam": False, "observer": True},
        "reasons": {"wrist_cam": "画面是夹爪内侧的暗面", "observer": "方块在桌面右侧，完整可见"},
        "agent": "vlm",
    },
)
```

**为什么这一步不能退化成阈值**：`frame.std() > 2` 能回答"这一帧不是空白"，
回答不了"夹爪是不是握着它"。本仓库提供一个 `PixelAgent` 作为降级实现，
它的 `reason` 会明写 **"cannot tell whether the frame shows the target, only whether it is
non-empty"**——于是报告里读得出证据的强弱，而不是把两种东西混成同一个布尔。

`RecordingAgent` 覆盖本项目真实的工作方式：把帧与问题落盘，由人或另一个进程里的 Agent
事后作答，再写回 `records[index]["verdict"]`。报告引用的是文件，不是断言。

## 5. probe 测出来的字段

| probe | 字段 | 测量方式 | 没有外部视角会怎样 |
|---|---|---|---|
| `reach` | `reach_samples` | 沿高度逐层向外推，直到到达误差超限 | 不知道"超限"是相对什么 |
| `look_offset` | `cameras[].look_offset_xy_m` | 光轴投射到桌面，减工具位置 | 落点无法解释 |
| `gripper` | `actuators.gripper` | 张开/闭合行程 + 手指长度变化 | 只能看到物体，看不到手指 |
| `visibility` | `sensors.grasp_vision` | 在抓取位姿渲染腕部帧，判断对象是否在画面内 | 结论只能是"看不见"，无法给出"外部看得见" |

`visibility` 这条尤其重要：它把"相机不能验证抓取"从**人的断言**变成**测出来的事实**，
而且它同时报告外部视角能看见——两者并列，才是完整的证据。

## 5.5 硬件侧：同一套 probe，换一个上下文

`tools/probe_hardware.py` 是这条主线的最后一格接线。它**故意不运行**——手臂上电、连在机器上，
而 reach probe 的做法是**把工具推到"到不了"为止**，那正是真实手臂会卡住或撞到的轨迹。

它要说明的是接口的对称性，而且**`body/probe.py` 一行都不用改**：

| `ProbeContext` | MuJoCo 上下文 | 硬件上下文 |
|---|---|---|
| `goto(x,y,z) -> 到达` | IK + 稳定 | IK + `servo_command` + 回读 |
| `jaw(fraction) -> 读数` | 滑移执行器 | 6 号舵机，20–140° |
| `look_point()` | 相机轴打到桌面 | FK + 档案里的相机位姿 |
| `tool_pose()` | site | FK |
| **`object_pose()`** | body | **外部相机 + 反投影** |
| `render(camera)` | 渲染器 | 监控相机流 |

最后两行是论证的落地：**硬件上没有任何本体视角能回答 `object_pose`**，所以上下文只能用外部相机回答它。
类型里没有捷径可走。

### 安全闸门（按生效顺序）

1. **没有 `--yes` 就没有动作**：只打印计划，退出 0
2. 计划是有界的：命名位姿集合、半径上限 190 mm、步数上限
3. 每一次移动前打印意图，移动后回读必须一致；**第一个不一致就中止**——这类手臂上，"没到位"本身就是信息
4. 每个 probe 必须显式选择（`--probe reach`），从不一次跑完
5. `object_pose` 依赖外部相机；没有就报错，**不拿腕部相机顶替**

测试断言了前两条：`test_without_yes_no_context_is_ever_constructed` 用 monkeypatch
把 `HardwareContext` 换成"一构造就失败"，然后确认两条无动作路径仍然返回 0；
`test_importing_the_script_does_not_import_the_arm_driver` 在子进程里确认**导入这个脚本不会导入串口驱动**——
一个"导入即连接"的模块是不能被安全地摆在仓库里的。

## 6. 边界

probe 目前只能跑在能提供上述上下文的仿真里。真机要跑同一套 probe，需要：

* 一个外部相机的外参（本项目里 `calib/` 有内参，外参待标定）；
* 把 `goto` 接到 `SerialRobot`（已有）；
* `object_pose` 从外部相机里检出（`observer_vision` 已有雏形）。

这三件事都是接线，不是新原理——这也正是为什么先把接口定下来是有价值的。
