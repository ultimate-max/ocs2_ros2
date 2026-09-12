# OCS2 Perceptive ANYmal 示例说明

本目录是 OCS2 的 ANYmal 感知四足运动示例。它使用 switched-model / ComKino 动力学、
步态切换、三维摆动轨迹、分段平面地形和可选的 loop-shaping MPC，使 ANYmal C 在
平地或预先给定的复杂高程图上完成模型闭环行走。

这里不是一个单独的 ROS 2 package，而是由 9 个相互配合的 package 组成的完整示例栈。
其中既有与机器人无关的四足 OCP，也有 ANYmal 的 Pinocchio 模型、ROS 节点、命令层、
地形模型和可视化。

![ANYmal 感知运动示例](../../.images/perception_basic.png)

---

## 1. 先明确这个示例能证明什么

本目录提供三种不同层级的运行方式：

1. 普通 MPC + dummy MRT：在默认平面地形上用 OCS2 rollout 积分模型；
2. loop-shaping MPC + dummy MRT：在普通模型外增加输入滤波器状态；
3. perceptive demo：从静态 PNG 构造高程图和分段平面地形，在同一进程内执行 MPC、
   模型 rollout，并在计算完成后用 RViz 循环回放。

尤其要注意：`perceptive_mpc_demo.launch.py` 不是 Gazebo 物理仿真，也不是实机控制器。
它没有电机、接触求解器、状态估计器、通信延迟或真实传感器噪声。它能验证：

- OCP、参考轨迹和步态能够组装；
- 给定地形能够生成平面区域、落足域和 SDF；
- MPC 在模型内部能够求得策略；
- 策略能够通过同一动力学模型 rollout；
- 规划轨迹、足端轨迹和地形能够被可视化。

它不能单独证明：

- Gazebo 中的接触和执行器能跟上该轨迹；
- 关节顺序、力矩符号和硬件接口完全正确；
- 在线感知的时间戳、坐标系和延迟满足闭环要求；
- 真实机器人可以安全越过相同障碍。

---

## 2. 总体架构

普通交互式 MPC 的数据流为：

```text
键盘步态 / 位姿 / 离线动作
            │
            ▼
ocs2_anymal_commands
            │ TargetTrajectories、ModeSchedule、GaitSequence
            ▼
ocs2_quadruped_interface
            │
            ├── RosReferenceManager：接收目标轨迹
            ├── GaitReceiver：接收步态
            ├── TerrainReceiver：接收可选分段平面地形
            └── SwingTrajectoryPlanner：更新落足和摆动轨迹
            │
            ▼
ocs2_anymal_mpc / ocs2_anymal_loopshaping_mpc
            │
            ├── MPC node：接收观测并求解
            └── dummy MRT：rollout、记录、RViz 可视化
```

静态地形感知 demo 的数据流不同：

```text
data/<terrain_name>.png
            │ 灰度 × terrain_scale
            ▼
GridMap elevation
            │
            ▼
Convex Plane Decomposition
            │
            ├── 平面区域和边界
            ├── 凸落足区域
            └── Signed Distance Field
            │
            ▼
SegmentedPlanesTerrainModel
            │
            ├── 地形适配后的机身参考
            └── SwingTrajectoryPlanner
                    │
                    ├── 名义落足点
                    ├── 三维摆动轨迹
                    └── 障碍距离
            │
            ▼
loop-shaping MPC + in-process MRT + model rollout
            │
            ▼
结果指标 + RViz 循环回放
```

---

## 3. 子包及职责

### 3.1 `ocs2_switched_model_interface`

与具体机器人 URDF 无关的四足最优控制核心，包含：

- 24 维 switched-model / ComKino 状态和输入定义；
- 自动微分动力学；
- 运动跟踪、落足、摩擦锥、关节/力矩限位和碰撞代价；
- 零接触力、足端法向位置和足端速度等约束；
- gait、mode schedule 和单腿接触逻辑；
- 名义落足点、五次样条和三维摆动轨迹；
- 平面、凸地形和 SDF 抽象接口。

### 3.2 `ocs2_anymal_models`

把 ANYmal URDF 转换为本示例需要的：

- Pinocchio 正运动学；
- 足端位置、速度和 Jacobian；
- 质心、质量和惯量计算；
- 解析三自由度腿 IK；
- frame 名称和关节顺序映射。

### 3.3 `ocs2_quadruped_interface`

把 switched-model、ANYmal 模型和 OCS2 求解器装配起来，提供：

- `QuadrupedPointfootInterface`；
- SQP/DDP MPC 工厂；
- MPC ROS 节点与 dummy MRT；
- gait、terrain 和 reference 接收器；
- TF、机器人、轨迹、落足点和局部地形可视化。

### 3.4 `ocs2_quadruped_loopshaping_interface`

在普通四足 OCP 外增加 loop-shaping 增广状态，并负责：

- 系统状态与增广状态转换；
- loop-shaping MPC 构造；
- loop-shaping dummy MRT 和可视化适配。

### 3.5 `ocs2_anymal_mpc`

普通、无 loop-shaping 的 ANYmal MPC 入口，包含：

- `ocs2_anymal_mpc_mpc_node`；
- `ocs2_anymal_mpc_dummy_mrt_node`；
- `c_series` 的任务和 SQP 配置；
- 平地交互 demo 的 launch。

### 3.6 `ocs2_anymal_loopshaping_mpc`

loop-shaping 和感知 demo 入口，包含：

- loop-shaping MPC node 与 dummy MRT；
- `PerceptiveMpcDemo.cpp` 单进程地形闭环；
- loop-shaping、感知分割和 RViz 配置；
- stairs、step、gaps、hurdles、side_gap、stepping_stones 等 PNG 地形。

### 3.7 `ocs2_anymal_commands`

把人的输入转换成 MPC 参考：

- 键盘选择 gait；
- 键盘输入相对位姿；
- 读取并回放离线动作 CSV；
- 根据局部地形调整机身高度和姿态；
- 从速度命令外推机身参考轨迹。

### 3.8 `segmented_planes_terrain_model`

把 `convex_plane_decomposition` 输出转换成 switched-model 可查询的地形对象：

- 查询某个世界系位置下方的局部平面；
- 在分段平面内部生长凸落足多边形；
- 沿两点连线查询最高障碍和高度剖面；
- 建立并查询三维 Signed Distance Field；
- 接收/发布 ROS 平面地形消息。

### 3.9 `ocs2_switched_model_msgs`

定义 gait 相关消息与服务：

- `Gait`；
- `GaitSequence`；
- `ScheduledGaitSequence`；
- `TrajectoryRequest`。

---

## 4. 最重要的状态、输入和坐标约定

### 4.1 24 维系统状态

switched-model 的状态为：

$$
x=
\begin{bmatrix}
\theta_{WB}^{XYZ} \\
p_{WB}^{W} \\
\omega_{B}^{B} \\
v_{B}^{B} \\
q_j
\end{bmatrix}
\in\mathbb{R}^{24}.
$$

各分块含义为：

- $\theta_{WB}^{XYZ}\in\mathbb{R}^3$：机身相对世界的 XYZ 内旋 Euler 角；
- $p_{WB}^{W}\in\mathbb{R}^3$：机身原点在世界坐标系的位置；
- $\omega_B^B\in\mathbb{R}^3$：机身角速度，在机体系表达；
- $v_B^B\in\mathbb{R}^3$：机身线速度，在机体系表达；
- $q_j\in\mathbb{R}^{12}$：四条腿的关节角。

这里不是 OCS2 centroidal model 中的归一化质心动量状态，也不是常见的 ZYX Euler
布局。跨模型转换时不能只按相同维数复制数据。

### 4.2 24 维系统输入

输入为：

$$
u=
\begin{bmatrix}
\lambda_{LF}^{B} \\
\lambda_{RF}^{B} \\
\lambda_{LH}^{B} \\
\lambda_{RH}^{B} \\
\dot q_j
\end{bmatrix}
\in\mathbb{R}^{24}.
$$

其中前 12 维是四个足端的接触力，后 12 维是关节速度。接触力 $\lambda_i^B$ 在
机体系表达，不是世界系接触力，也不是关节力矩。

### 4.3 腿和关节顺序

腿顺序固定为：

```text
LF, RF, LH, RH
```

每条腿内部顺序固定为：

```text
HAA, HFE, KFE
```

因此 12 维关节向量是：

$$
q_j=
\begin{bmatrix}
q_{LF,HAA},q_{LF,HFE},q_{LF,KFE},
q_{RF,HAA},q_{RF,HFE},q_{RF,KFE},
q_{LH,HAA},q_{LH,HFE},q_{LH,KFE},
q_{RH,HAA},q_{RH,HFE},q_{RH,KFE}
\end{bmatrix}^{\mathsf T}.
$$

URDF 或其他控制器可能采用 `LF, LH, RF, RH`。RF/LH 的差异必须在明确的接口边界
转换，不能假设 Pinocchio、ROS hardware 和 MPC 天然一致。

### 4.4 XYZ Euler 不是简单的数组标签

代码中的姿态是 XYZ 内旋，对应姿态映射、Euler 角导数和速度旋转都由
`core/Rotations.h` 处理。若外部系统使用 ZYX roll-pitch-yaw，应先构造旋转矩阵，再
重新提取目标约定的 Euler 角；不能把三个元素简单交换。

---

## 5. ComKino 动力学在做什么

系统状态导数由两部分组成：

$$
\dot x=
\begin{bmatrix}
\dot x_{\mathrm{base}} \\
\dot q_j
\end{bmatrix}.
$$

`ComKinoSystemDynamicsAd` 执行：

1. 从状态读取机身姿态、位置、机体系 twist 和关节角；
2. 从输入读取四足接触力和关节速度；
3. 用足端相对机身的位置计算接触 wrench；
4. 用质心模型计算机身局部加速度；
5. 把机体系线速度旋转到世界系得到位置导数；
6. 把机体系角速度转换成 XYZ Euler 角导数；
7. 令关节角导数直接等于输入中的关节速度。

每条腿的接触力对机身 wrench 的贡献为：

$$
w_i^B=
\begin{bmatrix}
r_{Bi}^B\times\lambda_i^B \\
\lambda_i^B
\end{bmatrix}.
$$

当前模型在计算机身加速度时假设关节加速度为零。动力学通过 CppAD 记录，运行时由
OCS2 请求函数值和一阶导数。

---

## 6. 接触模式、步态和切换系统

四条腿各占接触模式整数的一个 bit：

$$
\mathrm{mode}=8c_{LF}+4c_{RF}+2c_{LH}+c_{RH},
$$

其中 $c_i=1$ 表示该腿处于支撑相，$c_i=0$ 表示摆动相。

常用模式为：

- `FLY = 0`：四足均不接触；
- `RF_LH = 6`：右前、左后支撑；
- `LF_RH = 9`：左前、右后支撑；
- `STANCE = 15`：四足全部支撑。

步态有两种常用表达：

- `ModeSequenceTemplate`：绝对 switching time 和模式序列，适合键盘命令；
- `Gait`：周期、归一化事件相位和模式序列，适合内部循环拼接。

`GaitReceiver` 不在 ROS 回调里直接修改求解器正在使用的 gait。回调先在 mutex 下保存
一个更新动作，随后 `preSolverRun()` 在求解同步边界应用它，避免 ROS 回调与求解器
同时写 `GaitSchedule`。

`SwitchedModelModeScheduleManager::modifyReferences()` 在每次求解前：

1. 把 gait schedule 推进到当前 `initTime`；
2. 展开覆盖 MPC horizon 的 mode schedule；
3. 额外延长一小段参考，供摆动规划器处理 horizon 末端；
4. 接收新的 terrain model；
5. 根据当前状态、目标轨迹和接触时序重新生成摆动轨迹。

---

## 7. OCP 中包含哪些代价和约束

`QuadrupedPointfootInterface` 装配以下代价：

- `MotionTrackingCost`：跟踪目标机身状态、关节状态和输入；
- `FootPlacementCost`：让落足点留在凸落足区域内部；
- `CollisionAvoidanceCost`：利用 SDF 保持碰撞球和摆动足安全；
- `JointLimitCost`：关节位置和速度软限位；
- `TorqueLimitCost`：通过接触力和 Jacobian 近似关节力矩；
- `FrictionCones`：约束接触力处于摩擦锥内。

每条腿还装配三组随 mode 激活的等式约束：

- `ZeroForce`：摆动腿接触力为零；
- `EENormal`：足端满足当前支撑/摆动法向轨迹；
- `EEVel`：足端速度满足接触相或摆动相要求。

初始化时，接口先计算四足站立的重力补偿接触力和相应关节力矩，再在该名义工作点
构造连续时间 LQR 终端代价。loop-shaping 还会复用名义输入 Hessian 作为滤波设计所需
的代价矩阵。

---

## 8. 感知地形怎样进入 MPC

### 8.1 从高程图到分段平面

perceptive demo 调用 `loadGridmapFromImage()`，把 PNG 灰度转换成 `elevation` 层：

$$
h(x,y)=I(x,y)\,s_h,
$$

其中 $I$ 是归一化灰度，$s_h$ 是 `terrain_scale`。读取后还会减去地图原点
$(0,0)$ 的高度，使起点附近高程为零。

`PlaneDecompositionPipeline` 使用 `perception_parameters.yaml` 中的预处理、轮廓提取、
RANSAC、滑窗平面提取和后处理参数，把高程图分成多个近似平面区域。

### 8.2 `SegmentedPlanesTerrainModel` 提供什么

对于任意查询位置，它可以：

- 沿重力方向选取最合适的平面区域；
- 返回世界系局部地形平面；
- 在非凸平面边界内部生长一个 16 顶点凸多边形；
- 返回两点之间的最高障碍；
- 返回沿线高度剖面；
- 在指定高度区间内创建三维 SDF。

凸多边形供落足约束使用，SDF 供碰撞代价和摆动轨迹避障使用。它们不是同一个对象：
“脚落在哪里安全”和“脚从起点摆到终点途中是否碰障碍”是两个不同问题。

### 8.3 在线 terrain receiver 路径

普通 MPC ROS 节点还会创建 `TerrainReceiverSynchronizedModule`。它内部的
`SegmentedPlanesTerrainModelRos` 接收新的分段平面数据，`preSolverRun()` 只在发现
新地形时把 terrain pointer 移交给 mode schedule manager。

这意味着地形 ROS 回调、terrain model 构建和某次 MPC 真正使用新地形并非同一个
时刻。新地形需要经过同步模块边界，再由 swing planner 在参考更新阶段接管。

perceptive demo 不走这条在线订阅路径；它在程序启动时从 PNG 一次性构建地形，并
直接注册到 ReferenceManager。

---

## 9. 落足点和三维摆动轨迹

感知运动不是简单地把摆动足 $z$ 坐标抬高。`SwingTrajectoryPlanner` 同时处理：

1. gait 给出的支撑/摆动时间；
2. 机身目标轨迹；
3. 机器人运动学和名义站姿；
4. 局部平面及其凸边界；
5. 起落点之间的高程剖面；
6. SDF 碰撞间隙；
7. 摆动高度、速度和时间缩放参数。

典型链路为：

```text
ModeSchedule
  → 每条腿的 lift-off / touch-down 时间
  → 预测名义落足位置
  → 投影到合适的地形平面
  → 在凸落足域内保留安全边距
  → 查询起点到终点之间的最高障碍
  → 构造 SwingSpline3d / QuinticSplineSwing
  → OCP 约束读取期望足端位置和速度
```

`swingHeight` 是基础摆动高度，`sdfMidswingMargin` 是相对障碍 SDF 的中段安全间隙，
`terrainMargin` 是落足凸域的边界余量。三者作用不同，不能相互替代。

---

## 10. 普通 MPC 交互示例

### 10.1 构建

从工作空间根目录执行：

```bash
cd /home/ganhe/project/ocs2_ros2_ws
colcon build --symlink-install --packages-up-to ocs2_anymal_mpc
source install/setup.bash
```

### 10.2 启动

```bash
ros2 launch ocs2_anymal_mpc anymal_c.launch.py
```

launch 会启动：

- `robot_state_publisher`；
- RViz；
- 普通 MPC node；
- dummy MRT；
- gait command node；
- target command node；
- motion command node。

命令节点默认使用 `xterm -e` 打开独立终端。如果系统没有 xterm，可设置：

```bash
export OCS2_TERMINAL_PREFIX="gnome-terminal --"
ros2 launch ocs2_anymal_mpc anymal_c.launch.py
```

也可以设置成当前桌面环境支持的其他终端前缀。

### 10.3 基本操作

在 gait 窗口输入：

```text
list
trot
stance
```

在 target 窗口输入 6 个数：

```text
dx  dy  dz  roll_deg  pitch_deg  dyaw_deg
```

其中 $dx,dy,dyaw$ 相对当前机身参考，roll/pitch 是绝对角度命令。目标转换器还会使用
最新 MPC observation、名义 COM 高度和局部地形平面生成 `TargetTrajectories`。

motion command 用于选择并回放 `config/motions/` 下的离线动作。它同时发布目标轨迹和
对应 gait sequence，不适合当作任意导航命令。

---

## 11. loop-shaping MPC 交互示例

### 11.1 loop-shaping 是什么

loop-shaping 在原系统外增加线性滤波器状态。这里的滤波器覆盖 12 维接触力和 12 维
关节速度通道，因此：

```text
物理系统状态       24 维
滤波器状态         24 维
MPC 增广状态       48 维
```

机器人真实物理状态仍然是 24 维。求解器使用增广状态，让输入的高频变化具有明确的
动态和代价，从而整形接触力与关节速度带宽。

### 11.2 构建和启动

```bash
cd /home/ganhe/project/ocs2_ros2_ws
colcon build --symlink-install --packages-up-to ocs2_anymal_loopshaping_mpc
source install/setup.bash

ros2 launch ocs2_anymal_loopshaping_mpc anymal_c.launch.py
```

这个 launch 启动 loop-shaping MPC、dummy MRT、gait 和 target 命令，但默认不加载
PNG 感知地形，也不启动 motion command。不要因为包名包含 loopshaping 就认为它已经
自动接入复杂地形。

---

## 12. perceptive MPC 过障示例

### 12.1 推荐启动命令

默认是上楼、经过平台、再下楼的 stairs 场景：

```bash
source /home/ganhe/project/ocs2_ros2_ws/install/setup.bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py
```

默认参数为：

- `terrain_name:=stairs.png`；
- `terrain_scale:=1.28`；
- `forward_distance:=8.0`；
- `forward_velocity:=0.5`；
- `config_name:=c_series`；
- `adaptReferenceToTerrain:=true` 在节点参数中固定传入。

stairs 地图表示 8 级、每级约 $0.16\,\mathrm{m}$ 的高度，因此最高平台约为：

$$
8\times0.16=1.28\,\mathrm{m}.
$$

`forward_distance=8.0` 用于覆盖上楼、平台和下楼全过程。

### 12.2 其他地形

基础台阶：

```bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py \
  terrain_name:=step.png terrain_scale:=0.35 forward_distance:=3.0
```

侧向缺口：

```bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py \
  terrain_name:=side_gap.png terrain_scale:=0.35 forward_distance:=3.0
```

连续沟槽：

```bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py \
  terrain_name:=gaps.png terrain_scale:=1.0 forward_distance:=7.0
```

障碍条：

```bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py \
  terrain_name:=hurdles.png terrain_scale:=0.7 forward_distance:=7.0
```

踏脚石：

```bash
ros2 launch ocs2_anymal_loopshaping_mpc perceptive_mpc_demo.launch.py \
  terrain_name:=stepping_stones.png terrain_scale:=1.0 forward_distance:=7.0
```

这些 scale 和距离是各图当前示例值，不是通用地形参数。替换 PNG 后必须根据灰度代表
的真实高度和地图尺寸重新设定。

### 12.3 demo 内部时间线

程序使用：

- 初始 `STANCE`：$1.0\,\mathrm{s}$；
- 对角 trot 周期：$0.8\,\mathrm{s}$；
- trot 模式：`LF_RH → RF_LH`，半周期切换；
- 结束 `STANCE`：$1.0\,\mathrm{s}$；
- 模型闭环步长：$1/100\,\mathrm{s}$。

行走时间会向上取整到完整 gait 周期：

$$
N_{\mathrm{gait}}
=\left\lceil
\frac{d_{\mathrm{forward}}/v_{\mathrm{forward}}}{T_{\mathrm{gait}}}
\right\rceil,
$$

$$
T_{\mathrm{walk}}=N_{\mathrm{gait}}T_{\mathrm{gait}}.
$$

### 12.4 运行阶段与回放阶段

节点首先完整运行 MPC 闭环，并把每一步状态、输入、mode 和性能指标保存在内存中。
完成或失败后才进入可视化循环：

```text
阶段 A：计算
  100 Hz 设置 observation
  → advanceMpc()
  → updatePolicy()
  → rollout 一个时间步
  → 保存结果

阶段 B：回放
  发布闭环轨迹和目标轨迹
  → 发布 elevation / filtered map
  → 发布平面边界、inset 和 SDF
  → 按记录时间循环播放机器人状态
```

因此刚启动时 RViz 可能暂时没有运动画面，因为程序仍在完成整段闭环计算。终端中的
`t:` 输出代表计算进度，不是 Gazebo 实时时钟。

### 12.5 终端输出如何理解

计算完成后会打印：

- `Completed`：模型闭环完成计划时长的百分比；
- `average Cost`：各 MPC 时刻 cost 的平均值；
- `average/max Dynamics constr`：动力学违反量的统计；
- `average/max Equality constr`：等式约束违反量的统计。

这些指标用于判断模型优化是否数值可行。它们不是足端接触冲击、关节力矩饱和或实机
安全性的替代指标。

---

## 13. 地形适配后的机身参考

perceptive demo 先根据 forward velocity 外推水平运动参考，再根据地形调整机身参考。
它根据髋关节位置估计名义前后和左右站宽，并在机身覆盖区域内查询高程，而不是只取
机身中心正下方的一个像素。

目标状态中的世界系线速度、角速度会旋转到机体系后写入 24 维 switched-model 状态：

$$
v_B^B=R_{WB}^{\mathsf T}v_B^W,
\qquad
\omega_B^B=R_{WB}^{\mathsf T}\omega_B^W.
$$

`adaptReferenceToTerrain=false` 时使用默认水平 `TerrainPlane`，只适合用于对比参考适配
效果，不能关闭 swing planner 对已注册地形的全部使用。

---

## 14. ROS 话题和服务

交互式 demo 中的 robot name 在接口代码中写为 `anymal`，主要通信包括：

- `anymal_mpc_observation`：dummy MRT 发布当前观测，MPC 接收；
- `anymal_mpc_policy`：MPC 发布展平策略，dummy MRT 接收；
- `anymal_mpc_reset`：MRT 初始化 MPC；
- `anymal_mpc_target`：命令层发布目标轨迹；
- `anymal_mpc_mode_schedule`：键盘 gait 命令；
- `anymal_mpc_scheduled_mode_schedule`：指定绝对时间的 gait；
- `anymal_mpc_gait_schedule`：离线动作携带的 gait sequence；
- `/ocs2_anymal/localTerrain`：求解后拟合的局部地形平面。

感知 demo 的地形可视化话题使用相对名称：

- `elevation_map`；
- `filtered_map`；
- `boundaries`；
- `insets`；
- `signed_distance_field`。

机器人和规划可视化使用绝对名称，例如：

- `/ocs2_anymal/currentState`；
- `/ocs2_anymal/optimizedStateTrajectory`；
- `/ocs2_anymal/desiredBaseTrajectory`；
- `/ocs2_anymal/currentFeetPoses`；
- `/ocs2_anymal/currentCollisionSpheres`；
- `/ocs2_anymal/swing_planner/nominalFootholds_LF`；
- `/ocs2_anymal/swing_planner/trajectory_LF`，其他腿同理。

perceptive demo 是单进程 `MPC_MRT_Interface`，不依赖
`anymal_mpc_observation/policy/reset` 三个 ROS 通信接口。

---

## 15. 主要配置文件

### 15.1 普通 MPC `config/c_series/`

- `task.info`
  - model settings；
  - 摩擦、SDF、落足、关节和力矩软约束；
  - swing trajectory settings；
  - 默认平面、步态和初始状态；
  - MPC/DDP 设置和跟踪权重；
- `multiple_shooting.info`
  - SQP 离散步长、迭代次数、收敛和 line search；
- `targetCommand.info`
  - 键盘命令速度上限、名义 COM 高度和默认关节角；
- `frame_declaration.info`
  - URDF base、髋、膝、足端和关节名称映射。

### 15.2 loop-shaping / perceptive 配置

- `task.info`：与普通 MPC 相似，但包含感知落足和 SDF 所需设置；
- `loopshaping.info`：接触力和关节速度的滤波器；
- `multiple_shooting.info`：loop-shaping SQP 设置；
- `perception_parameters.yaml`：平面分割流水线参数；
- `config/rviz/demo_config.rviz`：感知 demo 显示配置。

当前 `task.info` 中常见参数包括：

- `algorithm = SQP`；
- `frictionCoefficient = 0.5`；
- `swingHeight = 0.08`；
- `sdfMidswingMargin = 0.04`；
- perceptive 配置的 `terrainMargin = 0.04`；
- `mpcDesiredFrequency = 20`；
- dummy 的 `mrtDesiredFrequency = 400`。

perceptive demo 自己以 100 Hz 做 in-process 闭环，这个频率与交互 dummy 配置中的
`mrtDesiredFrequency` 不是同一个量。

---

## 16. 构建全部示例和运行测试

构建顶层 loop-shaping package 会递归构建大部分依赖：

```bash
cd /home/ganhe/project/ocs2_ros2_ws

colcon build --symlink-install --packages-up-to \
  ocs2_anymal_loopshaping_mpc

source install/setup.bash
```

若希望明确构建所有本目录 package：

```bash
colcon build --symlink-install --packages-select \
  ocs2_switched_model_msgs \
  ocs2_switched_model_interface \
  ocs2_anymal_models \
  segmented_planes_terrain_model \
  ocs2_anymal_commands \
  ocs2_quadruped_interface \
  ocs2_quadruped_loopshaping_interface \
  ocs2_anymal_mpc \
  ocs2_anymal_loopshaping_mpc
```

运行相关测试：

```bash
colcon test --packages-select \
  ocs2_switched_model_interface \
  ocs2_anymal_models \
  ocs2_anymal_commands \
  ocs2_anymal_mpc \
  ocs2_anymal_loopshaping_mpc

colcon test-result --verbose
```

修改自动微分函数、状态维数或模型表达式后，如果仍加载旧动态库，应清理相应 codegen
目录或启用重新编译。不要只删除整个工作空间；应先确认 `task.info` 中的 library folder
和模型名。

---

## 17. 常见问题和排查顺序

### 17.1 launch 找不到终端或命令窗口没有出现

默认前缀是 `xterm -e`。确认安装 xterm，或设置 `OCS2_TERMINAL_PREFIX`。perceptive
demo 本来就不会启动 gait、target、motion 命令窗口，它的场景在节点中预先生成。

### 17.2 MPC 一直站立

交互式 demo 的初始 gait 是 `STANCE`。在 gait 窗口输入 `trot`，并在 target 窗口给出
前向目标。还要确认命令话题存在订阅者：

```bash
ros2 topic info /anymal_mpc_mode_schedule --verbose
ros2 topic info /anymal_mpc_target --verbose
```

ROS 实际解析出的名称可能受 namespace 影响，可先用 `ros2 topic list` 确认。

### 17.3 policy 已发布但 dummy 不运动

检查：

1. MPC 是否完成 reset；
2. `anymal_mpc_observation` 是否持续更新；
3. `anymal_mpc_policy` 是否有消息；
4. dummy 是否在 spin MRT callback；
5. 新 policy 是否通过 `updatePolicy()` 切换；
6. 时间是否位于 policy horizon 内。

### 17.4 地形显示正常但脚不选择正确落足区

地图 Marker 发布成功只证明可视化路径存在。继续检查：

- `SegmentedPlanesTerrainModel` 是否真的注册到 ReferenceManager；
- 平面分割是否产生有效 `planarRegions`；
- 目标位置是否位于地图范围；
- 凸区域 inset 和 `terrainMargin` 是否过大；
- gait 和 swing planner 是否已经在新的求解周期更新；
- 腿顺序是否仍为 LF、RF、LH、RH。

### 17.5 机器人姿态、足端或力方向明显错误

逐项检查：

- Euler 是 XYZ 内旋还是外部系统的 ZYX；
- 机身速度是 base frame 还是 world frame；
- 接触力是 base frame 还是 world frame；
- Pinocchio/URDF 关节顺序是否经过 mapping；
- 四条腿是否发生 RF/LH 交换；
- frame declaration 中的 root、tip 和 joint 名是否与 URDF 一致。

### 17.6 perceptive demo 启动后 RViz 暂时不动

程序先计算完整闭环，之后才进入回放循环。观察终端中不断增加的 `t:`。如果输出停止并
打印 `MPC failed`，应查看其后的异常信息；如果仍在正常增加，则继续等待模型计算结束。

### 17.7 台阶高度不对

`terrain_scale` 表示白色像素对应的总高度，不是单级台阶高度。stairs 当前最高平台是
$1.28\,\mathrm{m}$，基础 step 示例使用 $0.35\,\mathrm{m}$。替换图片或修改灰度后应
同时核对 scale、地图分辨率、行走距离和参考适配。

### 17.8 CppAD 动态库仍像旧模型

修改状态表达式、URDF、frame 或自动微分函数后，旧 codegen library 可能仍被复用。
设置 `recompileLibraries`，或只清理该模型对应的自动生成目录，再重新构建和启动。

### 17.9 `TF_OLD_DATA` 或机器人模型不显示

检查：

- RViz Fixed Frame；
- `robot_state_publisher` 是否读取到正确 `robot_description`；
- TF 和 `joint_states` 的时间戳是否单调；
- 仿真重启后是否仍有旧 RViz/TF consumer；
- RViz RobotModel 的 description topic/parameter 是否正确。

---

## 18. 推荐源码阅读顺序

建议按“数据语义 → OCP → 机器人模型 → ROS 节点 → 感知 demo”的顺序阅读：

1. `ocs2_switched_model_interface/core/SwitchedModel.h`
   - 先记住状态、输入、坐标系和腿序；
2. `core/MotionPhaseDefinition.h`、`logic/Gait.h`、`logic/GaitSchedule.cpp`
   - 理解 mode bit 和 gait；
3. `dynamics/ComKinoSystemDynamicsAd.cpp`
   - 理解 24 维状态怎样积分；
4. `ocs2_quadruped_interface/QuadrupedPointfootInterface.cpp`
   - 查看 OCP 具体加入了哪些代价和约束；
5. `ocs2_anymal_models/FrameDeclaration.cpp` 和 `QuadrupedPinocchioMapping.cpp`
   - 理解 URDF 名字和关节顺序；
6. `foot_planner/SwingTrajectoryPlanner.cpp`、`FootPhase.cpp`、`SwingSpline3d.cpp`
   - 理解落足与摆动；
7. `segmented_planes_terrain_model/SegmentedPlanesTerrainModel.cpp`
   - 理解局部平面、凸区域和高度查询；
8. `ocs2_quadruped_interface/QuadrupedMpcNode.cpp`
   - 理解 gait、terrain、reference 和 solver synchronized modules；
9. `ocs2_anymal_commands` 三个 node 和对应 README
   - 理解用户命令如何进入 ReferenceManager；
10. `ocs2_anymal_loopshaping_mpc/PerceptiveMpcDemo.cpp`
    - 最后串起静态地形、参考、MPC、rollout 和可视化。

各子包均有自己的 README，适合在读到对应层时继续查看：

- [`ocs2_switched_model_interface`](ocs2_switched_model_interface/)；
- [`ocs2_anymal_models`](ocs2_anymal_models/)；
- [`ocs2_quadruped_interface`](ocs2_quadruped_interface/)；
- [`ocs2_quadruped_loopshaping_interface`](ocs2_quadruped_loopshaping_interface/)；
- [`ocs2_anymal_commands`](ocs2_anymal_commands/)；
- [`ocs2_anymal_mpc`](ocs2_anymal_mpc/)；
- [`ocs2_anymal_loopshaping_mpc`](ocs2_anymal_loopshaping_mpc/)；
- [`segmented_planes_terrain_model`](segmented_planes_terrain_model/)；
- [`ocs2_switched_model_msgs`](ocs2_switched_model_msgs/)。

---

## 19. 总结

这个示例的核心不是“看到地形 Marker”，而是下面这条完整链：

```text
地形高程
  → 平面分割、凸落足域和 SDF
  → 地形适配后的机身参考
  → gait / ModeSchedule
  → 每条腿的名义落足和三维摆动轨迹
  → ComKino OCP 的代价与约束
  → SQP/DDP policy
  → 模型 rollout 或外部控制器执行
```

排查时也应沿同一顺序逐层验证：

```text
状态/输入和腿序
  → URDF/frame/mapping
  → gait 和目标轨迹
  → terrain 是否真正进入 ReferenceManager
  → swing planner 是否更新
  → OCP 函数值和 Jacobian
  → MPC 是否生成有效策略
  → MRT/rollout 是否消费新策略
  → 最后才是物理接触、WBC 和执行器跟踪
```
