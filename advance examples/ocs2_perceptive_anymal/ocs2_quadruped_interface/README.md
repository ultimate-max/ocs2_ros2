# ocs2_quadruped_interface

四足 switched-model 的 **OCS2 RobotInterface 实现**，以及接到 ROS 的 MPC / dummy / 可视化函数。

本包**没有可执行节点**。`ocs2_anymal_mpc` 的 `AnymalMpcNode` / `AnymalDummyMRT` 在 `main` 里构造模型和求解器，再调用这里的 `quadrupedMpcNode` / `quadrupedDummyNode`。

本包**不绑定具体机器人名字**：构造时注入运动学、质心模型、关节名和机身坐标系。ANYmal 通过 `ocs2_anymal_mpc` 的 `getAnymalInterface()` 填好 Pinocchio 模型后，实际 `new` 的是本包的 `QuadrupedPointfootInterface`。

```
ocs2_anymal_models          URDF → 运动学 / 质心 / IK
        │
        ▼
getAnymalInterface()        ← ocs2_anymal_mpc
        │
        ▼
QuadrupedPointfootInterface ← 本包：装配 OCP
        │
        ├─ getDdpMpc / getSqpMpc     构造求解器
        ├─ quadrupedMpcNode          订 observation，发策略
        └─ quadrupedDummyNode        MRT dummy：收策略、积分、画 RViz
```

---

## 新手需要先记住的状态约定

与 `ocs2_switched_model_interface` 一致，各 24 维：

```
state 24 = [eulerXYZ, p_world, ω_base, v_base, q_joint12]
input 24 = [λ_base 4×3, q̇_joint12]
腿序 LF, RF, LH, RH
```

- 每腿关节 **HAA, HFE, KFE**。
- `ω_base`、`v_base`、接触力 `λ` 都在 **机体系**。
- Euler 是 **XYZ 内旋**。
- 接触模式是 0–15 的整数：`LF*8 + RF*4 + LH*2 + RH*1`，`STANCE=15`。

可视化取 `observation.state` 的前 24 维。loopshaping 增广状态更长，dummy 会先拆开再交给本包的 visualizer。

---

## 两类职责

### 1. OCP 装配（不涉及 ROS）

| 类 / 函数 | 作用 |
| --- | --- |
| `QuadrupedInterface` | `RobotInterface` 基类。持有运动学、质心、ModeScheduleManager、默认步态、初始状态，并提供 `createDynamics()` 等工厂 |
| `QuadrupedPointfootInterface` | 点足具体装配：动力学 `ComKinoSystemDynamicsAd`、跟踪代价、摩擦锥、零力约束、足端摆动/速度约束、LQR 终端代价 |
| `loadQuadrupedSettings` | 读 `task.info` |
| `getDdpMpc` / `getSqpMpc` | 做成 GaussNewton DDP 或 SQP 的 `MPC_BASE` |

`QuadrupedInterface` 构造时会建 `GaitSchedule`、`SwingTrajectoryPlanner` 和默认的 `PlanarTerrainModel`。感知地形要等 MPC 节点里的 `TerrainReceiver` 在运行中替换。

### 2. ROS 节点函数和可视化

| 函数 / 类 | 作用 |
| --- | --- |
| `quadrupedMpcNode` | 挂步态/地形/摆动可视化模块，用 `MPC_ROS_Interface` 订 observation、发策略 |
| `quadrupedDummyNode` | MRT dummy：收策略、可选动力学积分、可视化、写 CSV 日志。不接硬件 |
| `QuadrupedVisualizer` | 当前足端/力/支撑多边形、参考轨迹、优化轨迹 |
| `QuadrupedTfPublisher` | `world → base` TF + `joint_states` |
| `QuadrupedLogger` | 析构时把观察写成 CSV |
| `SwingPlanningVisualizer` | 名义落足和摆动速度箭头 |
| `TerrainPlaneVisualizer` | `/ocs2_anymal/localTerrain` 平板 |
| `TerrainReceiver` | 把分段平面地形写进 MPC 的 `TerrainModel` |

MPC 节点函数里的 `robotName` 写死为 `anymal`，要和命令节点话题前缀一致。

---

## 源文件怎么读

建议顺序：

| 文件 | 作用 |
| --- | --- |
| `QuadrupedInterface.h/.cpp` | 基类：状态约定、ModeScheduleManager、OCP 零件工厂 |
| `QuadrupedPointfootInterface` | 真正往 `OptimalControlProblem` 里 add 代价和约束 |
| `QuadrupedMpc` | DDP / SQP 工厂 |
| `QuadrupedMpcNode` | ROS MPC 循环 |
| `QuadrupedDummyNode` | dummy MRT 循环 |
| `QuadrupedVisualizer` + `QuadrupedTfPublisher` | RViz / TF |
| `SwingPlanningVisualizer` / `TerrainPlaneVisualizer` / `TerrainReceiver` | 求解器同步模块：摆动与地形 |

`launch/visualization.launch.py` 只开 RViz，加载 `config/config.rviz`。被 `ocs2_anymal_mpc` 和 `ocs2_anymal_loopshaping_mpc` 的 launch include。

---

## 话题一览（实现里 `robotName = anymal`）

MPC / dummy 走 OCS2 通用前缀 `<robot>_mpc_*`（observation、策略、target）。可视化额外发：

| 话题 | 内容 |
| --- | --- |
| `/ocs2_anymal/currentState` | 足端、力、CoP、支撑多边形 |
| `/ocs2_anymal/currentFeetPoses` | 四足位姿 |
| `/ocs2_anymal/currentCollisionSpheres` | 碰撞球 |
| `/ocs2_anymal/desiredBaseTrajectory` 等 | 参考机身 / 足端轨迹 |
| `/ocs2_anymal/optimizedStateTrajectory` | MPC 优化轨迹和未来落足 |
| `/ocs2_anymal/localTerrain` | 拟合的局部平面 |
| `/ocs2_anymal/swing_planner/...` | 名义落足、摆动箭头 |
| `joint_states` + TF `world → base` | 给机器人模型显示 |

Logger 默认写 `/tmp/ocs2/QuadrupedDummyNodeLog.txt`，表头风格对齐命令层的关节空间 CSV。
