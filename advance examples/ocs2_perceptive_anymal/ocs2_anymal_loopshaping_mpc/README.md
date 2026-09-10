# OCS2 Anymal Loopshaping MPC

感知 MPC：在普通四足 OCP 上加 **loopshaping 滤波器增广**，并（在 demo 里）接上
分段平面地形。机器人真实状态仍是 24 维；求解器看到 48 维 = 24 + 24 滤波器。

```
PNG 高程图 / 键盘命令
        │
        ▼
ocs2_anymal_loopshaping_mpc     ← 本包
  getAnymalLoopshapingInterface  普通接口 + loopshaping.info
  mpc_node / dummy_mrt           交互式（无地形图）
  perceptive_demo                读 PNG、平面分割、过障
        │
        ▼
ocs2_quadruped_loopshaping_interface
segmented_planes_terrain_model
ocs2_anymal_mpc::getAnymalInterface
```

This package provided a perceptive mpc demo to allow Anymal_c robot to cross different terrains.

## 1. Build the package

```bash
cd ~/ros2_ws/
colcon build --packages-up-to ocs2_anymal_loopshaping_mpc --symlink-install
```

## 2. Perceptive MPC demo

In this launch file, you can try different terrains.

### 2.1 stairs (31 cm tread / 16 cm riser, up then down)

Default. Walk +x up 8 steps, across a 1.2 m landing, then back down to z=0.

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py
```

Equivalent explicit args: `terrain_name:=stairs.png terrain_scale:=1.28 forward_distance:=8.0`

### 2.2 basic step

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py \
  terrain_name:=step.png terrain_scale:=0.35 forward_distance:=3.0
```

![basic](../../../.images/perception_basic.png)

### 2.3 side gap

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py \
  terrain_name:=side_gap.png terrain_scale:=0.35 forward_distance:=3.0
```

![side](../../../.images/perception_side.png)

### 2.4 gaps

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py terrain_name:=gaps.png terrain_scale:=1.0 forward_distance:=7.0
```

![gap](../../../.images/perception_gap.png)

### 2.5 hurdles

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py terrain_name:=hurdles.png terrain_scale:=0.7 forward_distance:=7.0
```

![hurdles](../../../.images/perception_hurdles.png)

### 2.6 stepping stones

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py terrain_name:=stepping_stones.png terrain_scale:=1.0 forward_distance:=7.0
```

![stones](../../../.images/perception_stones.png)

---

## 新手需要先记住的

### loopshaping 是什么

`loopshaping.info` 里的 `s_inv_filter` 会在 12 维接触力和 12 维关节速度上各串一个
一阶滤波器。加载时把 S^{-1} 再 invert 成 S，类型是 eliminate-pattern：
求解器优化滤波后的输入，原接触力 / 关节速度由滤波器状态还原。
这样高频力抖会更贵，接触更平滑。

滤波器状态 24 维，和 `LoopshapingDimensions.h` 里的 `FILTER_STATE_DIM` 一致。

### 两个 launch 不要混

| | `anymal_c.launch.py` | `perceptive_mpc_demo.launch.py` |
| --- | --- | --- |
| 节点 | mpc_node + dummy_mrt + gait/target | 只有 perceptive_demo |
| 地形 | 默认水平面 | `data/<terrain_name>` PNG |
| 命令窗口 | 有（无 motion） | 无，轨迹在节点内算死 |

### demo 参数

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `terrain_name` | `stairs.png` | `data/` 下的高程图 |
| `terrain_scale` | `1.28` | 灰度 → 高度的缩放（楼梯白色=1.28 m） |
| `forward_distance` | `8.0` | 要走的前方距离 [m]（上楼+平台+下楼） |
| `forward_velocity` | `0.5` | 单位 m/s |
| `adaptReferenceToTerrain` | `true` | 机身参考贴地形外推 |

PNG 在节点里被减掉 (0,0) 处高度，所以起点附近高程为零。步态是 1 s 站立 →
若干 0.8 s trot → 再站立。闭环 100 Hz。

`PerceptiveMpcDemo` 用 `ament_index` 找本包 share 里的 `config/` 和 `data/`。
URDF 来自 `ocs2_robotic_assets`，分割参数来自本包 `config/perception_parameters.yaml`。
整条楼梯 demo 的依赖都在 `ocs2_ros2` 内（外加 ROS 发行版的 `rviz2` / `xacro`）。

---

## 配置（`config/c_series/`）

| 文件 | 作用 |
| --- | --- |
| `task.info` | 与普通 MPC 同结构，关节限位更紧，`gripperForce=-25`，摆动带 SDF 间隙 |
| `loopshaping.info` | S^{-1} 滤波器 |
| `multiple_shooting.info` | SQP，多了 `alpha_min` / 日志 |
| `frame_declaration.info` | URDF 名字对照 |

键盘位姿命令仍读 `ocs2_anymal_mpc` 的 `targetCommand.info`。

---

## 源文件怎么读

| 文件 | 作用 |
| --- | --- |
| `AnymalLoopshapingInterface` | 普通接口 + 滤波器定义 |
| `AnymalLoopshapingMpcNode.cpp` | 交互式求解入口 |
| `AnymalLoopshapingDummyMrt.cpp` | 增广状态 dummy |
| `PerceptiveMpcDemo.cpp` | 过障闭环 |
| `launch/perceptive_mpc_demo.launch.py` | 推荐过障入口 |
