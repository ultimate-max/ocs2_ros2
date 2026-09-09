# ocs2_anymal_commands

ANYmal 四足机器人的**人机交互命令层**。

本包**不求解 MPC**，也不直接给关节发力矩。它只做一件事：把人的意图
（终端键盘输入、离线录制的动作 CSV）翻译成 MPC 能跟踪的

- `TargetTrajectories`：期望时间 / 状态 / 输入序列
- 步态信息：`ModeSequenceTemplate` 或 `Gait`

然后通过 ROS 2 话题或服务交给 `ocs2_anymal_mpc`。

典型启动方式是 `ocs2_anymal_mpc/launch/mpc.launch.py`：三个命令节点各自开一个终端窗口。

```
键盘 / 离线 CSV
        │
        ▼
ocs2_anymal_commands          ← 本包
  gait_command_node           选步态（trot / stance / ...）
  target_command_node         给相对位姿目标
  motion_command_node         回放离线动作
        │
        ▼  ROS 话题 / 服务
ocs2_anymal_mpc               ← 真正做最优控制
        │
        ▼
机器人 / dummy MRT 仿真
```

---

## 新手需要先记住的几个概念

### 1. switched-model 的状态和输入（各 24 维）

来自 `ocs2_switched_model_interface`：

```
state  = [ eulerXYZ(3),  p_world(3),  ω_base(3),  v_base(3),  q_joint(12) ]
input  = [ λ_base(4×3),  q̇_joint(12) ]
```

- 腿顺序固定为 **LF, RF, LH, RH**（左前、右前、左后、右后）。
- 每条腿 3 个关节：**HAA, HFE, KFE**。
- 接触力 `λ` 在 **机体系** 表达；CSV 里记录的世界系力会被本包旋转过去。
- Euler 角是 **XYZ 内旋**（先绕世界 X 滚转，再绕新 Y 俯仰，再绕新 Z 偏航）。

### 2. 接触模式是一个 0–15 的整数

四条腿各占 1 bit：`mode = LF*8 + RF*4 + LH*2 + RH*1`。

| 名字 | 数值 | 含义 |
| --- | --- | --- |
| `FLY` | 0 | 四脚腾空 |
| `LF_RH` | 9 | 对角小跑的一组支撑 |
| `RF_LH` | 6 | 对角小跑的另一组支撑 |
| `STANCE` | 15 | 四足全着地 |

`gait.info` 里写的是名字，CSV 里写的是 0/1 接触标志，本包负责互相转换。

### 3. 步态有两种表达

- **`ModeSequenceTemplate`**：给人看、给键盘用。绝对切换时刻 + 模式序列，例如 trot 的 `[0, 0.35, 0.70]`。
- **`Gait`**：给 MPC 内部用。周期时长 + 归一化相位 `(0, 1)` 上的切换点。

键盘选步态走第一种；离线动作 CSV 解码成第二种。

### 4. 地形平面 `TerrainPlane`

局部地面用一个点和一个姿态表示：法向是地形系的 z 轴。位姿命令和机身参考外推都会把期望高度 / 姿态贴到这块平面上，避免在斜坡上仍然按“水平站立”去跟踪。

---

## 三个可执行节点

都由 `mpc.launch.py` 拉起。`prefix`（默认 `xterm -e`）让每个节点独占一个终端，因为它们都从 **stdin 读键盘**。

### `gait_command_node`

- 配置：`config/gait.info`
- 发布：`anymal_mpc_mode_schedule`（`ocs2_msgs/ModeSchedule`）
- 用法：终端输入 `trot`、`stance`、`list` 等

只换接触节奏，不改“走到哪”。要同时给位置目标，用下面的节点。

### `target_command_node <task.info>`

- 配置：启动参数里的 `task.info`（速度上限、名义质心高度、默认关节角）
- 订阅：`/ocs2_anymal/localTerrain`（可视化 Marker，可选）
- 发布：MPC 目标轨迹（经 `TargetTrajectoriesKeyboardPublisher`）
- 用法：输入 6 个数

```
dx  dy  dz  roll_deg  pitch_deg  dyaw_deg
```

`dx/dy/dyaw` 相对当前机身；`roll/pitch` 是绝对角（度）；`z` 会再投影到地形并加上名义 COM 高度。

### `motion_command_node <dummy|controllerName>`

- 配置：`config/motions.info` + `config/motions/*.txt`
- 参数 `dummy`：直接发话题，给本地 dummy MRT 仿真用
- 其它字符串：当作控制器命名空间，调用 `<name>/trajectory_request` 服务

动作文件是录好的一整段轨迹（机身 + 关节 + 接触），适合演示固定技能，不适合随意导航。

---

## 源文件怎么读

建议按“先入口、后库”的顺序：

| 文件 | 作用 |
| --- | --- |
| `src/AnymalGaitNode.cpp` | 步态节点入口 |
| `src/AnymalPoseCommandNode.cpp` | 位姿节点入口 |
| `src/AnymalMotionCommandNode.cpp` | 动作节点入口，在 Dummy / Controller 之间二选一 |
| `ModeSequenceKeyboard` | 读 `gait.info`，键盘 → 模式模板 |
| `PoseCommandToCostDesiredRos` | 6 维键盘命令 → 两点 `TargetTrajectories` |
| `MotionCommandInterface` | 读 CSV、键盘选动作名 |
| `MotionCommandDummy` | 把动作对齐到当前 MPC 时间后发话题 |
| `MotionCommandController` | 把动作打包成服务请求 |
| `LoadMotions` | CSV 解码，两种表头（关节空间 / 笛卡尔足端） |
| `TerrainAdaptation` | 把期望位置、姿态贴到地形平面 |
| `ReferenceExtrapolation` | 由速度命令向前积分机身参考（感知 MPC 内部也会用） |

库被 `ocs2_quadruped_interface` 链接，所以即使你不跑这三个节点，地形适配和参考外推仍可能出现在 MPC 内部。

---

## 配置

### `config/gait.info`

Boost INFO 格式。`list` 给出可输入的名字；每个名字下面是：

- `modeSequence`：一个周期内依次激活的接触模式
- `switchingTimes`：长度比模式多 1。第一个必须是 `0`，最后一个是周期时长（秒）

`;` 后面是注释。

### `config/motions.info`

- `dt`：重采样最小间隔。接触模式没变、且时间间隔小于 `dt` 的点会被丢掉
- `motionList`：动作名；对应文件是 `config/motions/<name>.txt`

CSV **第一行必须是规定好的列名**，列顺序错了会直接抛异常，避免状态被静默装错。

---

## 话题一览（`robotName = anymal`）

| 方向 | 话题 / 服务 | 谁用 |
| --- | --- | --- |
| 发布 | `anymal_mpc_mode_schedule` | 步态节点 |
| 发布 | `anymal_mpc_target` | Dummy 动作后端 |
| 发布 | `anymal_mpc_gait_schedule` | Dummy 动作后端 |
| 订阅 | `anymal_mpc_observation` | Dummy：取当前 MPC 时间 |
| 订阅 | `/ocs2_anymal/localTerrain` | 位姿命令、Dummy：局部地面 |
| 服务客户端 | `<controller>/trajectory_request` | Controller 动作后端 |
