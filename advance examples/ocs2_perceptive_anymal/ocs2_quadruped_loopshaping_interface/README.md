# ocs2_quadruped_loopshaping_interface

在 `ocs2_quadruped_interface` 外包一层 **loopshaping** 的接口库。

本包同样**没有可执行节点**。`ocs2_anymal_loopshaping_mpc` 先 `getAnymalInterface` 得到点足 OCP，再读 `loopshaping.info`，把名义代价的 `dfduu` 填进滤波器权重，然后构造本包的 `QuadrupedLoopshapingInterface`。

```
QuadrupedPointfootInterface     24 维机器人 OCP
        │
        ▼
LoopshapingDefinition           线性滤波器（loopshaping.info）
        │
        ▼
QuadrupedLoopshapingInterface   本包：增广系统
        │
        ├─ getDdpMpc / getSqpMpc
        ├─ quadrupedLoopshapingMpcNode
        └─ quadrupedLoopshapingDummyNode
```

MPC / dummy 节点函数与非 loopshaping 版本一一对应，只是求解器和积分都作用在增广系统上。可视化、地形、步态接收全部复用 `ocs2_quadruped_interface`。

---

## loopshaping 是什么

给系统**输入通道**串一组线性滤波器，让 MPC 优化整形后的输入，用来抑制高频力（以及输入里的关节速度通道）。

机器人真实状态不变：

```
state 24 = [eulerXYZ, p_world, ω_base, v_base, q_joint12]
input 24 = [λ_base 4×3, q̇_joint12]
腿序 LF, RF, LH, RH
```

求解器看到的状态更长：

```
solver state = [ 系统 24 维 | 滤波器状态 ]
```

维数写在 `LoopshapingDimensions.h`，当前写死为：

| 符号 | 值 | 含义 |
| --- | --- | --- |
| `SYSTEM_STATE_DIM` | 24 | 机器人状态 |
| `SYSTEM_INPUT_DIM` | 24 | 机器人输入 |
| `FILTER_STATE_DIM` | 24 | 滤波器状态（与输入同维） |
| `FILTER_INPUT_DIM` | 24 | 滤波器输入 |
| `STATE_DIM` | 48 | 增广状态 |
| `INPUT_DIM` | 24 | 增广输入 |

传递函数不在本包里。ANYmal 的 `loopshaping.info` 由 `ocs2_anymal_loopshaping_mpc` 加载成 `ocs2::LoopshapingDefinition`。本包只约定维数，并用该定义去增广 OCP。

构造 `QuadrupedLoopshapingInterface` 时，会用四足站立的重力补偿输入求滤波器平衡点，再和 `initialRobotState` 拼成 48 维初始状态，避免起步时滤波器从零状态冲一下。

---

## 和普通接口的对应关系

| 普通 `ocs2_quadruped_interface` | 本包 |
| --- | --- |
| `QuadrupedInterface` / `QuadrupedPointfootInterface` | `QuadrupedLoopshapingInterface`（包一层） |
| `getDdpMpc` / `getSqpMpc` | 同名，参数换成增广 interface |
| `quadrupedMpcNode` | `quadrupedLoopshapingMpcNode` |
| `quadrupedDummyNode` | `quadrupedLoopshapingDummyNode` |

MPC 节点仍然挂 `GaitReceiver`、`TerrainReceiver`、局部地形可视化和摆动规划可视化，但它们加在 `LoopshapingSynchronizedModule` 上，回调里拿到的是系统量。

Dummy 用 `LoopshapingDummyObserver` 把 48 维观察拆开，再交给原来的 `QuadrupedVisualizer` / `QuadrupedLogger`。日志写 `/tmp/ocs2/QuadrupedLoopshapingDummyNodeLog.txt`。

话题前缀同样写死 `anymal`，RViz 仍用 `ocs2_quadruped_interface/launch/visualization.launch.py`。

---

## 源文件怎么读

| 文件 | 作用 |
| --- | --- |
| `LoopshapingDimensions.h` | 增广维数 |
| `QuadrupedLoopshapingInterface` | 包底层四足 interface，准备 48 维初值和增广 rollout |
| `QuadrupedLoopshapingMpc` | DDP / SQP 工厂 |
| `QuadrupedLoopshapingMpcNode` | ROS MPC 循环 |
| `QuadrupedLoopshapingDummyNode` | dummy MRT 循环 |

先读懂 `ocs2_quadruped_interface/README.md`，再看本包：本包几乎不重复装配 OCP，只做增广和节点包装。
