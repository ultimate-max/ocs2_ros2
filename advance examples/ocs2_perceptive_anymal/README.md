# Perceptive Locomotion Control for Anymal

ETH 的 **OCS2 感知四足控制** 示例：ANYmal 用 switched-model MPC 在平面或分段平面地形上行走。
本目录是一组互相依赖的 ROS 2 包，不是单个可执行文件。

```
人（键盘 / 离线 CSV）
        │
        ▼
ocs2_anymal_commands              命令层：步态、位姿、动作回放
        │
        ▼
ocs2_anymal_mpc                   普通 MPC 节点（无地形感知）
ocs2_anymal_loopshaping_mpc       感知 MPC 节点（loopshaping + 地形）
        │
        ▼
ocs2_quadruped_interface          把模型和 OCP 接到 ROS / dummy MRT
ocs2_quadruped_loopshaping_interface
        │
        ▼
ocs2_switched_model_interface     核心：24 维状态、动力学、代价、约束、摆动规划
ocs2_anymal_models                Pinocchio 运动学 / 惯量 / IK
segmented_planes_terrain_model    把凸平面分割结果变成 TerrainModel
ocs2_switched_model_msgs          步态与轨迹的 ROS 消息
```

下面三个 README 是运行入口；看代码从本页的「建议阅读顺序」走。

- [ocs2_anymal_models](ocs2_anymal_models/)：URDF 可视化
- [ocs2_anymal_mpc](ocs2_anymal_mpc/)：基础 MPC + dummy 仿真
- [ocs2_anymal_loopshaping_mpc](ocs2_anymal_loopshaping_mpc/)：感知 MPC，能过台阶 / 缝隙 / 石块

![perception_basic](../../.images/perception_basic.png)

---

## 新手先记住的状态

四足 switched-model（`ocs2_switched_model_interface`）里，状态和输入都是 **24 维**：

```
state  = [ eulerXYZ(3),  p_world(3),  ω_base(3),  v_base(3),  q_joint(12) ]
input  = [ λ_base(4×3),  q̇_joint(12) ]
```

- 腿顺序固定 **LF, RF, LH, RH**；每腿关节 **HAA, HFE, KFE**。
- 接触力在 **机体系**。接触模式是 0–15 的整数：`LF*8 + RF*4 + LH*2 + RH*1`，`STANCE=15`，`FLY=0`。
- Euler 是 **XYZ 内旋**。

命令层把人的意图变成 `TargetTrajectories` + 步态；MPC 在这套状态上做最优控制。

---

## 两个可运行的栈

| | 普通 MPC | 感知 / loopshaping MPC |
| --- | --- | --- |
| 启动 | `ros2 launch ocs2_anymal_mpc anymal_c.launch.py` | `ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py` |
| 接口包 | `ocs2_quadruped_interface` | `ocs2_quadruped_loopshaping_interface` |
| 地形 | 默认水平面 | `segmented_planes_terrain_model` 提供的凸平面 + SDF |
| 额外状态 | 无 | loopshaping 滤波器状态，用来整形接触力带宽 |

loopshaping 的含义：在接触力通道上串一个线性滤波器，把高频力抖掉，再对「增广后的系统」做 MPC。机器人真实状态仍是 24 维，求解器看到的状态更长。

---

## 建议阅读顺序

1. `ocs2_anymal_commands/README.md` — 人怎么给命令（已有较细注释）
2. `ocs2_switched_model_interface` 的 `core/SwitchedModel.h` — 状态约定
3. `logic/` — 步态如何变成每条腿的支撑/摆动时间
4. `foot_planner/` + `cost/` + `constraint/` + `dynamics/` — OCP 里有什么
5. `ocs2_anymal_models` — URDF 怎么变成 Com / Kinematics
6. `ocs2_quadruped_interface` — OCP 怎么接到 MPC 节点和 dummy 可视化
7. `ocs2_anymal_mpc` / `ocs2_anymal_loopshaping_mpc` — 可执行入口和配置

---

## 包一览

| 包 | 干什么 |
| --- | --- |
| `ocs2_switched_model_msgs` | `Gait`、`GaitSequence`、`TrajectoryRequest` 等消息 |
| `ocs2_switched_model_interface` | 与具体 URDF 无关的四足 OCP：动力学、代价、约束、摆动、地形接口 |
| `ocs2_anymal_models` | ANYmal C 的 Pinocchio 模型、坐标系声明、IK |
| `segmented_planes_terrain_model` | 凸平面分割 → 局部平面 / 凸落足域 / 有符号距离场 |
| `ocs2_quadruped_interface` | `RobotInterface` 实现、MPC/dummy 节点、RViz 可视化 |
| `ocs2_quadruped_loopshaping_interface` | 在上一包外包一层 loopshaping |
| `ocs2_anymal_commands` | 键盘步态 / 位姿 / 离线动作 |
| `ocs2_anymal_mpc` | 普通 MPC 的 launch、配置、可执行文件 |
| `ocs2_anymal_loopshaping_mpc` | 感知 MPC 的 launch、配置、越障 demo |

代码注释面向新手，用中文说明「这段在整条流水线里干什么」，不改控制逻辑。
