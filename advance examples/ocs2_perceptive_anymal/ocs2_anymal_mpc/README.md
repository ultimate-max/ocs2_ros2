# OCS2 Anymal MPC

无 loopshaping 的**普通 MPC** 入口。状态就是 switched-model 的 24 维，默认水平地面。

```
键盘 / 离线 CSV
        │
        ▼
ocs2_anymal_commands          三个命令节点（本 launch 会一起拉起）
        │
        ▼
ocs2_anymal_mpc               ← 本包
  mpc_node                    求解 SQP/DDP
  dummy_mrt                   rollout + RViz
        │
        ▼
ocs2_quadruped_interface      OCP、可视化
ocs2_anymal_models            URDF 运动学
```

This package provide a mpc example for Anymal quadruped robot. Besides the basic movement like ocs2_legged_robot_ros, this example provided "demo_motion" example.

![image-20240806094724070](../../../.images/anymal_mpc.png)

* build command
```bash
cd ~/ros2_ws/
colcon build --packages-up-to ocs2_anymal_mpc
```

* launch command
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ocs2_anymal_mpc anymal_c.launch.py
```

会弹出若干 xterm：一个 dummy MRT，三个命令窗口。步态窗口输入 `trot` 或 `list`；
位姿窗口输入 `dx dy dz roll pitch dyaw`（后三个是度）。要过台阶 / 缝隙请改用
`ocs2_anymal_loopshaping_mpc` 的 perceptive demo。

---

## 新手需要先记住的

- 这是「平地 MPC」。地形默认 `terrainPlane` 全零，即水平面。
- `getAnymalInterface` 读 `config/c_series/task.info` + `frame_declaration.info`，
  向 `ocs2_anymal_models` 要运动学 / COM / IK，再交给 `QuadrupedPointfootInterface`。
- `algorithm` 默认 **SQP**，求解器细节在 `multiple_shooting.info`。改成 DDP 才会读
  `task.info` 里的 `ddp{}`。
- 命令节点来自 `ocs2_anymal_commands`，本包只 `exec_depend` 它。

---

## 配置（`config/c_series/`）

| 文件 | 谁读 | 内容 |
| --- | --- | --- |
| `task.info` | loadQuadrupedSettings + MPC/DDP | 摩擦锥、关节限位、摆动、初始状态、跟踪权重、MPC 频率 |
| `multiple_shooting.info` | SQP | 离散步长、SQP 迭代、线搜索 |
| `targetCommand.info` | target_command_node | 平移/旋转速度上限、名义 COM 高度、默认站立关节角 |
| `frame_declaration.info` | FrameDeclaration | 与 models 包那份相同的 URDF 名字对照 |

`task.info` 里的 `tracking_cost_weights` 是二次跟踪代价的对角权重，越大跟得越紧。
`defaultModeSequenceTemplate` 是启动时的默认步态，演示里是 1 s 的 `STANCE`。
键盘再发 `trot` 才会换成对角小跑。

---

## 源文件怎么读

| 文件 | 作用 |
| --- | --- |
| `AnymalInterface` | URDF + 配置 → QuadrupedInterface |
| `AnymalMpcNode.cpp` | mpc_node 入口，按 algorithm 选 DDP/SQP |
| `AnymalDummyMRT.cpp` | dummy_mrt 入口 |
| `launch/anymal_c.launch.py` | 推荐启动入口 |
| `launch/mpc.launch.py` | 真正拼节点图 |

---

## 话题（由 quadruped_interface / commands 使用）

命令节点发布 `anymal_mpc_mode_schedule`、`anymal_mpc_target` 等；dummy 订阅
`anymal_mpc_observation` 的对端是 MPC 节点。具体名字见 `ocs2_anymal_commands/README.md`。
