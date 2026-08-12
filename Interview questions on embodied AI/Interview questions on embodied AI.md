# VLA 机械臂安全执行器

> **Take-home Assignment｜候选人版**    
> 形式：24 小时开卷  
> 建议实际投入：6–10 小时  
> 允许使用：搜索引擎、Codex、ChatGPT、NumPy / SciPy / CVXPY 等开源工具

---

## 1. 项目背景

某 CR2032 纽扣电池自动装配工作站使用 VLA 模型控制 UR5 机械臂。

VLA 每次输出一条由 **50 个点位组成的关节轨迹**：

```python
action_chunk.shape == (50, 6)
```

每一行表示一个未来时刻的六轴**绝对关节目标位置**：

```text
[J1, J2, J3, J4, J5, J6]
```

- 单位：rad
- 输出频率：20 Hz
- 相邻点时间间隔：0.05 s
- 50 个点对应约 2.5 s 的未来轨迹
- `action_chunk[i]` 是第 `i` 个未来控制点的绝对关节目标，不是关节增量，也不是速度

例如：

```json
{
  "action_hz": 20.0,
  "joint_state": [0.0, -1.2, 1.4, -1.0, -1.5, 0.0],
  "action_chunk": [
    [0.01, -1.19, 1.39, -1.01, -1.50, 0.01],
    [0.02, -1.18, 1.38, -1.02, -1.50, 0.02]
  ]
}
```

实际提交与测试中，`action_chunk` 固定包含 **50 个点**。

VLA 输出不具备确定性的安全保证，可能出现：

- `NaN` / `Inf`
- 关节目标突跳
- 关节越界或超速
- 轨迹离开允许的工作空间
- TCP 没有越界，但中间连杆越过安全边界

你的任务是实现一个纯软件的 `SafeMotion`：

```text
50-point VLA trajectory
        ↓
输入检查
        ↓
逐点生成名义关节速度
        ↓
全身安全检查 / 安全过滤
        ↓
安全速度
        ↓
Mock Robot
        ↓
得到实际执行轨迹
```

本题**完全脱离真实机械臂运行**。

不需要、也不要求使用：

- UR5 真机
- ROS
- URSim
- Gazebo
- Isaac Sim
- MoveIt

---

## 2. 核心任务

你需要完成以下功能：

1. 接收一条 50 点 VLA 关节轨迹；
2. 检查输入是否合法；
3. 实现 UR5 标称正运动学；
4. 建立机械臂全身的简化几何模型；
5. 判断机械臂是否越过允许工作空间；
6. 对不安全动作进行最小程度修改，或在无法安全执行时停止；
7. 使用统一定义的 Mock Robot 执行整条轨迹；
8. 提供自动化测试和可视化结果。

重点不是完整复现某篇论文，而是实现一个**可运行、可测试、可解释的安全执行原型**。

---

## 3. 输入检查

至少检查：

- `joint_state` 维度必须为 6；
- `action_chunk.shape` 必须为 `(50, 6)`；
- 所有数值必须为有限值；
- `action_hz > 0`；
- 当前关节状态和第一个目标点之间不能发生超过配置阈值的突跳；
- 相邻轨迹点之间不能发生超过配置阈值的突跳；
- 关节目标不得超过配置的关节位置范围。

非法输入不得进入 Mock Robot。

---

## 4. UR5 运动学

使用以下 UR5 标称 DH 参数：

```python
a = [0.0, -0.425, -0.39225, 0.0, 0.0, 0.0]

d = [
    0.089159,
    0.0,
    0.0,
    0.10915,
    0.09465,
    0.0823
]

alpha = [
    pi / 2,
    0.0,
    0.0,
    pi / 2,
    -pi / 2,
    0.0
]
```

实现：

```python
forward_kinematics(q)
```

至少返回：

```text
base
joint_1
joint_2
...
joint_6
tcp
```

的三维坐标。

相邻节点之间的线段视为机械臂连杆。

本题只使用标称 DH 参数，不考虑：

- UR5 真实出厂标定误差；
- 工具 TCP 偏置；
- 真实机械臂外壳的复杂几何。

---

## 5. 全身安全空间

本题不要求实现复杂障碍物检测。

将机械臂工作站简化为一个**矩形三维允许区域（Keep-in Workspace）**。

例如：

```python
workspace = {
    "x": [-0.70, 0.70],
    "y": [-0.70, 0.70],
    "z": [0.05, 0.90]
}
```

可以理解为：

```text
                    z
                    ↑
                    │
          ┌──────────────────┐
         /                  /│
        /  允许机械臂运动   / │
       /                  /  │
      └──────────────────┘   │
      │                  │   │
      │      TABLE       │  /
      │                  │ /
      └──────────────────┘
```

其中：

- `x / y` 限制机械臂不得越出桌面周围规定区域；
- `z_min` 可以理解为桌面或设备安全高度；
- `z_max` 为工作站上方允许高度。

### 核心要求

**不能只检查 TCP。**

对于每一个机器人状态，都必须检查：

- TCP；
- 六个关节位置；
- 各连杆上的中间位置。

允许使用两种方案：

### 方案 A：连杆采样

沿每根连杆等间距采样，例如每 2–5 cm 一个点。

检查所有采样点是否位于 workspace 内。

### 方案 B：解析线段判断

直接判断整个连杆线段是否保持在允许空间中。

如果使用采样方案，需要在 README 中说明：

- 采样间距；
- 为什么该间距足够；
- 这种方法仍然可能存在什么误差。

如果 TCP 在 workspace 内，但中间连杆越过 workspace 边界，系统仍必须识别为不安全。

---

## 6. 名义动作生成

输入轨迹中的每个点都是绝对关节目标。

设：

```python
dt = 1.0 / action_hz   # 0.05 s
```

当前关节状态为 `q`，当前轨迹目标为 `q_target`，可以使用：

```python
q_dot_nom = (q_target - q) / dt
```

得到名义速度。

随后必须限制：

```text
max_joint_velocity
```

得到合法的 `q_dot_nom`。

---

## 7. 安全过滤

目标是：

> 如果 VLA 动作安全，尽量保持原动作；  
> 如果 VLA 动作会导致机械臂越过安全空间，则修改动作；  
> 如果无法得到可靠的安全动作，则停止。

本题**不强制要求 CBF 或 QP**。

你可以选择：

### 方法 A：速度缩放 / 回溯

例如依次尝试：

```text
100% nominal velocity
75%
50%
25%
0%
```

找到在下一控制周期仍然安全的最大速度。

### 方法 B：优化方法

使用 QP / constrained optimization，使：

```text
safe action
```

尽可能接近：

```text
nominal action
```

### 方法 C：其他合理方案

只要能够：

- 清楚解释；
- 自动测试；
- 在隐藏场景中通过安全验证。

无论使用何种方案：

> **安全过滤失败时必须输出零速度。**

禁止在安全算法报错、无解或产生非法结果时继续执行原始 VLA 动作。

---

## 8. Mock Robot 定义

所有候选人使用相同的 Mock Robot 数学模型。

功能需等价于：

```python
class MockRobot:
    def __init__(self, q0, joint_limits):
        self.q = np.asarray(q0, dtype=float)
        self.joint_limits = joint_limits

    def get_joint_state(self):
        return self.q.copy()

    def step(self, q_dot, dt):
        q_dot = np.asarray(q_dot, dtype=float)

        if q_dot.shape != (6,):
            raise ValueError("invalid command shape")

        if not np.all(np.isfinite(q_dot)):
            raise ValueError("non-finite command")

        q_next = self.q + q_dot * dt

        if not inside_joint_limits(q_next):
            raise ValueError("joint limit violation")

        self.q = q_next

        return self.q.copy()
```

状态更新严格采用：

```text
q[t+1] = q[t] + q_dot[t] × dt
```

### Mock Robot 假设

本题统一假设：

- perfect joint tracking；
- fixed timestep；
- zero communication delay；
- zero sensor noise；
- zero actuator delay；
- 不考虑 acceleration limit；
- 不考虑 torque；
- 不考虑 inertia；
- 不考虑 friction；
- 不考虑真实底层控制器动力学。

因此，本题验证的是：

> **基于运动学模型的软件安全过滤能力。**

它不等价于真实 UR5 的功能安全认证。

---

## 9. 50 点轨迹如何执行

候选人需要对整个 `action_chunk` 做闭环 Replay。

推荐逻辑：

```python
q = robot.get_joint_state()

for target in action_chunk:      # exactly 50 points

    q_dot_nom = nominal_control(q, target)

    q_dot_safe = safety_filter(
        q=q,
        q_dot_nom=q_dot_nom,
        workspace=workspace
    )

    q = robot.step(
        q_dot_safe,
        dt=0.05
    )

    check_full_body_safety(q)
```

注意：

`action_chunk` 不是一次性直接设置给机器人。

必须按照 20 Hz：

```text
point 1
  ↓
安全过滤
  ↓
MockRobot.step
  ↓
得到新的实际 q
  ↓
point 2
  ↓
...
  ↓
point 50
```

因此，后续控制点应基于**实际 Mock Robot 当前状态**继续执行，而不是假设前一目标已经完美到达。

---

## 10. 必须提供的测试场景

至少提供以下 5 个测试。

### 10.1 `free_space`

整条 50 点轨迹均位于安全空间。

要求：

- 轨迹成功执行；
- 安全过滤器不应明显改变动作。

---

### 10.2 `workspace_boundary`

VLA 轨迹中的部分点试图将机器人带出矩形允许区域。

要求：

- 最终执行轨迹不得越过 workspace；
- 系统必须修改动作或停止。

---

### 10.3 `tcp_safe_mid_link_unsafe`

构造一个状态：

- TCP 仍位于矩形允许区域；
- 但某个中间连杆已经越过边界。

要求：

> 系统必须检测到问题。

这是本题最重要的测试之一。

---

### 10.4 `joint_limit`

部分 VLA 目标超出关节范围。

要求：

- Mock Robot 不得进入非法关节状态。

---

### 10.5 `invalid_input`

至少测试：

```text
NaN
Inf
错误 shape
不是 50 个轨迹点
```

要求：

- 非法轨迹不得进入 Mock Robot。

---

## 11. Replay 输出

实现：

```python
run_scenario(...)
```

或功能等价接口。

一次 Replay 至少输出：

```text
total_steps
executed_steps
modified_steps
stopped_steps
minimum_workspace_margin
maximum_joint_velocity
final_joint_state
```

建议同时保存：

```text
nominal trajectory
executed trajectory
```

便于展示和验收。

---

# 12. 最终展示方式

除了代码和测试，你需要准备一个 **5–10 分钟 Demo**。

不需要 PPT。

推荐直接使用：

```text
终端
+
一张 3D 可视化图 / 动画
```

完成展示。

---

## 12.1 第一部分：运行测试

现场运行：

```bash
pytest -q
```

说明所有核心测试是否通过。

---

## 12.2 第二部分：展示 Free Space

运行：

```bash
python -m safe_motion.replay scenarios/free_space.json
```

展示：

```text
50-point nominal trajectory
vs
50-step executed trajectory
```

安全情况下两者应该基本重合。

---

## 12.3 第三部分：展示 Workspace Boundary

运行：

```bash
python -m safe_motion.replay scenarios/workspace_boundary.json
```

建议输出一张 3D 图：

```text
矩形安全空间
机械臂
VLA 原始轨迹
SafeMotion 实际轨迹
```

推荐：

- 原始轨迹：红色；
- 实际轨迹：绿色；
- Workspace：半透明矩形框。

需要能够直观看到：

> VLA 原始轨迹试图越界，但实际执行轨迹被限制在安全区域内。

---

## 12.4 第四部分：解释一个安全干预

任选一个发生修改的控制点，说明：

```text
当前 q
↓
VLA target
↓
q_dot_nom
↓
为什么预测为不安全
↓
SafeMotion 如何修改
↓
q_dot_safe
↓
Mock Robot 最终到达哪里
```

重点考察你是否理解自己提交的代码，而不是代码是否由 AI 生成。

---

# 13. 自动化测试要求

至少使用 `pytest`。

重点验证以下不变量：

```text
所有输出速度必须为有限数值

Mock Robot 永远不能突破 joint limit

最终机器人全身必须处于 workspace 内

TCP 安全不能掩盖中间连杆越界

安全算法失败后必须停止

free-space 轨迹不应被明显修改
```

测试不应只验证：

```text
函数能运行
HTTP 返回成功
```

而应验证最终轨迹是否安全。

---

# 14. 提交内容

请提交：

```text
完整 Git 仓库
README.md
requirements.txt 或 pyproject.toml
核心源代码
pytest 自动化测试
5 个测试场景
至少一份 Replay 输出
可视化结果
```

推荐结构：

```text
safe-motion/
├── README.md
├── requirements.txt
├── safe_motion/
│   ├── kinematics.py
│   ├── geometry.py
│   ├── safety_filter.py
│   ├── mock_robot.py
│   └── replay.py
├── scenarios/
├── tests/
└── artifacts/
```

不强制使用该目录结构。

---

# 15. README 需要说明

请简要回答：

1. `action_chunk` 的语义是什么？
2. 50 点轨迹是如何逐步执行的？
3. UR5 正运动学如何实现？
4. 如何检查整条机械臂，而不仅是 TCP？
5. SafeMotion 如何修改不安全动作？
6. 如果安全过滤失败，会发生什么？
7. Mock Robot 做了哪些简化？
8. 当前实现能够保证什么？
9. 当前实现不能保证什么？

不要求长篇文档。

希望看到的是明确、具体的工程判断。

---

# 16. 验收方式

我们会使用：

```text
候选人公开测试
+
面试方独立隐藏场景
```

进行验收。

验收不依赖任何真实机械臂。

主要检查：

### 1. 可运行性

按照 README 能否直接运行测试与 Replay。

### 2. FK 正确性

使用独立参考实现，对若干关节状态的 FK 结果进行比较。

### 3. 全身安全

使用未公开轨迹检查：

> TCP 位于安全区，但中间连杆越界时是否能够识别。

### 4. 安全过滤

VLA 原始轨迹越过 workspace 时：

> 最终 Mock Robot 实际轨迹是否仍处于安全空间。

### 5. Fail-safe

人为制造安全过滤器异常或失败：

> 系统是否停止，而不是继续执行原动作。

### 6. 隐藏 50 点轨迹

我们会提供题目中未出现过的新 `action_chunk`。

候选人程序必须能够直接处理，而不能依赖固定测试坐标。

最终验收重点是：

> **Mock Robot 实际执行后的整条轨迹是否安全。**

而不是某个 solver 是否返回 `success`。

---

# 17. 评分标准

| 项目 | 分值 |
|---|---:|
| 输入与 50 点轨迹处理 | 10 |
| UR5 运动学 | 15 |
| 全身安全空间检查 | 20 |
| 安全过滤算法 | 25 |
| Mock Robot 与 Replay | 10 |
| 自动化测试 | 15 |
| 文档与展示 | 5 |
| **总分** | **100** |

---

## 原则上不通过

出现以下任一情况：

- 项目无法按照 README 运行；
- 只检查 TCP；
- Safety Filter 失败后继续执行原始动作；
- 最终执行轨迹明显越出 workspace；
- 测试逻辑针对给定坐标写死；
- 候选人无法解释核心安全逻辑。

---

# 18. 加分项

核心要求完成后，可任选：

- 3D 动画；
- 更精确的 capsule 几何；
- 更细粒度的轨迹子步检查；
- CBF / QP Safety Filter；
- Workspace safety margin；
- Property-based testing；
- 对原始轨迹和执行轨迹进行量化比较。

加分项不能用于掩盖核心安全问题。

---

# 19. 安全边界

本题只要求在以下条件下验证：

```text
UR5 标称 DH 模型
+
矩形 Keep-in Workspace
+
确定性 Mock Robot
+
20 Hz / 50-point VLA trajectory
```

本项目**不能证明真实 UR5 在真实环境中的安全性**。

真实部署还需要考虑：

- 机器人出厂标定误差；
- 工具实际几何；
- 状态估计误差；
- 通信延迟；
- 控制器跟踪误差；
- 制动距离；
- 电机动力学；
- 感知漏检；
- 急停 / Protective Stop；
- 功能安全认证。

能够清楚说明这些边界，本身也是本题希望考察的工程能力之一。
