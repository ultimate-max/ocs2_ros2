# OCS2 ROS 接口模块说明

本文档说明 `ocs2_ros_interfaces` 的职责、MPC/MRT 通信模型、ROS 2 话题与服务、
消息转换、参考轨迹输入、同步模块、测试用虚拟闭环以及可视化辅助函数。它面向第一次
接触 OCS2 ROS 通信层的读者，也可作为排查“观测已经发布但 MPC 不求解”“策略已经
发布但控制端没有更新”等问题时的索引。

这个包不是某一台机器人的完整控制器，也不定义机器人的状态和输入含义。它提供的是
一组通用通信组件，由上层机器人包创建 ROS 节点、构造 OCS2 求解器和状态估计器，并
把这些组件连接起来。

---

## 1. 这个包解决什么问题

OCS2 内部使用 Eigen 向量、`SystemObservation`、`TargetTrajectories`、
`PrimalSolution` 和控制器对象。ROS 2 节点之间却只能传输消息和服务。因此本包负责
以下边界：

```text
用户命令 / 交互 Marker
        │
        ▼
TargetTrajectories ROS 消息
        │
        ▼
ReferenceManager ──────────────┐
                               │ 目标轨迹和模式时序
机器人测量 / 仿真状态          ▼
        │                 MPC 求解器
        ▼                       │
MRT 发布 SystemObservation      │ PrimalSolution + Controller
        │                       ▼
        └──────────────► MPC policy ROS 消息
                                │
                                ▼
                         MRT 解包并缓存策略
                                │
                                ▼
                    evaluatePolicy / rolloutPolicy
```

各目录的职责如下：

- [`common`](include/ocs2_ros_interfaces/common)：OCS2 类型与 ROS 消息互相转换；
- [`mpc`](include/ocs2_ros_interfaces/mpc)：在 ROS 观测回调中运行 MPC，并发布策略；
- [`mrt`](include/ocs2_ros_interfaces/mrt)：发布观测、接收策略，以及提供测试用虚拟闭环；
- [`synchronized_module`](include/ocs2_ros_interfaces/synchronized_module)：把 ROS 参考
  和求解器观测回调接入 OCS2 同步模块；
- [`command`](include/ocs2_ros_interfaces/command)：键盘、交互 Marker、手柄等目标输入；
- [`visualization`](include/ocs2_ros_interfaces/visualization)：构造 RViz Marker 的辅助函数；
- [`multiplot`](multiplot)：从策略消息提取性能指标，供绘图工具订阅；
- [`launch`](launch)：性能指标启动文件和其他 OCS2 包复用的 launch 辅助函数。

---

## 2. MPC、MRT 和 ReferenceManager 分别是什么

### 2.1 MPC：负责重新求解最优控制问题

`MPC_BASE` 接收当前时间和状态，从当前工作点重新求解有限时域最优控制问题。求解
结果不仅包括离散的状态和输入轨迹，还包括可在轨迹之间求值的控制器。

`MPC_ROS_Interface` 只是 `MPC_BASE` 外面的 ROS 通信壳。它不实现具体动力学、代价、
约束或求解算法。

### 2.2 MRT：负责实时跟踪最新策略

MRT 是 Model Reference Tracking。`MRT_ROS_Interface` 继承 `MRT_BASE`，负责：

1. 把控制端当前观测发布给 MPC；
2. 接收 MPC 发布的最新策略；
3. 将消息反序列化成 `PrimalSolution` 和控制器对象；
4. 把新策略放入 `MRT_BASE` 缓冲区。

接收回调只把策略放进 buffer。控制循环还必须调用 `updatePolicy()`，才能把 buffer 中
的新策略切换成当前正在使用的策略。随后才能调用 `evaluatePolicy()`：

```cpp
mrt.spinMRT();
if (mrt.updatePolicy()) {
  // 新策略现在已经成为当前策略。
}

mrt.evaluatePolicy(time, measuredState,
                   optimizedState, optimizedInput, plannedMode);
```

因此“订阅到了 policy 消息”和“控制循环已经使用该 policy”是两个不同时间点。

### 2.3 ReferenceManager：保存目标轨迹和模式时序

`ReferenceManagerInterface` 保存求解器使用的：

- `TargetTrajectories`：期望时间、状态和输入轨迹；
- `ModeSchedule`：混杂系统的事件时间和模式序列。

`RosReferenceManager` 是装饰器。它在原有 ReferenceManager 外面增加 ROS 订阅功能，
但不会改变具体机器人解释参考轨迹和模式的方式。

一个容易混淆的边界是：`MPC_ROS_Interface` 当前并不在 `launchNodes()` 中直接创建
目标轨迹订阅者。通常由 `RosReferenceManager::subscribe()` 订阅
`<prefix>_mpc_target` 和 `<prefix>_mode_schedule`。

---

## 3. 话题和服务命名

所有核心通信名称都由 `topicPrefix` 拼接得到。假设：

```cpp
const std::string topicPrefix = "legged_robot";
```

则主要接口为：

- `legged_robot_mpc_observation`
  - 类型：`ocs2_msgs/msg/MpcObservation`
  - 发布者：`MRT_ROS_Interface`
  - 订阅者：`MPC_ROS_Interface`、键盘/Marker 命令组件；
- `legged_robot_mpc_policy`
  - 类型：`ocs2_msgs/msg/MpcFlattenedController`
  - 发布者：`MPC_ROS_Interface`
  - 订阅者：`MRT_ROS_Interface`；
- `legged_robot_mpc_reset`
  - 类型：`ocs2_msgs/srv/Reset`
  - 服务端：`MPC_ROS_Interface`
  - 客户端：`MRT_ROS_Interface`；
- `legged_robot_mpc_target`
  - 类型：`ocs2_msgs/msg/MpcTargetTrajectories`
  - 发布者：命令组件
  - 订阅者：`RosReferenceManager`；
- `legged_robot_mode_schedule`
  - 类型：`ocs2_msgs/msg/ModeSchedule`
  - 订阅者：`RosReferenceManager`。

Marker 自动定位还可能使用：

- `<prefix>_left_end_effector_pose`；
- `<prefix>_right_end_effector_pose`。

`JoystickMarkerWrapper` 当前固定订阅相对话题 `joy`。大多数核心 publisher 和
subscriber 使用 depth 为 1 的默认 QoS，意味着消费者关注最新数据，而不是积压的
历史观测或旧策略。手柄订阅的 depth 为 10。

命名时必须区分字符串拼接和 ROS namespace。例如 `topicPrefix="robot"` 产生的是
`robot_mpc_policy`，不是自动产生 `/robot/mpc_policy`。若需要 namespace，应在节点、
launch remap 或传入的 prefix 中统一设计。

---

## 4. `RosMsgConversions`：消息转换边界

主要声明位于：

- `include/ocs2_ros_interfaces/common/RosMsgConversions.h`；
- `src/common/RosMsgConversions.cpp`。

### 4.1 `SystemObservation`

OCS2 观测包含：

$$
o=(t,x,u,m),
$$

其中 $t$ 是时间，$x$ 是当前状态，$u$ 是当前输入，$m$ 是当前系统模式。转换函数为：

```cpp
createObservationMsg(observation);
readObservationMsg(observationMsg);
```

状态和输入在 OCS2 内通常使用 `scalar_t`，而消息中的数组是 `float`。发送时会转换为
单精度，接收时再转换回 `scalar_t`。因此 ROS 传输不会保留 double 的全部有效位数。
这通常足够用于在线通信，但不适合把策略消息当作无损数值归档格式。

### 4.2 `TargetTrajectories`

目标轨迹由三个数组组成：

$$
\mathcal{T}_{\mathrm{target}}
=\left(\{t_k\},\{x_k^{\mathrm{des}}\},\{u_k^{\mathrm{des}}\}\right).
$$

对应函数为：

```cpp
createTargetTrajectoriesMsg(targetTrajectories);
readTargetTrajectoriesMsg(targetTrajectoriesMsg);
```

读取时要求状态轨迹非空，否则直接抛出异常。具体状态和输入向量每一维代表什么，由
上层机器人模型及其命令转换回调决定，本包不会验证语义、坐标系或关节顺序。

### 4.3 `ModeSchedule`

`ModeSchedule` 包含事件时间 `eventTimes` 和模式序列 `modeSequence`。例如：

```text
eventTimes   = [1.0, 1.4]
modeSequence = [15, 9, 6]
```

它表示在两个事件时间处分三段采用三个模式。模式整数怎样对应接触组合，仍由机器人包
定义；本包只复制时间和模式编号。

### 4.4 性能指标、约束和乘子

本包还能转换：

- `PerformanceIndex`：merit、cost、动力学违反量、等式约束 SSE 和 Lagrangian；
- `Constraint`：某个时间点的约束向量；
- `LagrangianMetrics`：penalty 和约束值；
- `Multiplier`：penalty 和 Lagrange multiplier。

这些消息主要供在线诊断、绘图和 `SolverObserver` 使用，不参与控制器本身的数值求值。

---

## 5. `MPC_ROS_Interface`：从观测到策略

### 5.1 启动时创建什么

`launchNodes(node)` 创建：

```text
订阅 <prefix>_mpc_observation
发布 <prefix>_mpc_policy
提供 <prefix>_mpc_reset 服务
```

随后函数内部调用 `spin()`，这是阻塞循环。因此通常应在专门的 MPC 可执行程序或
线程中调用，而不是期望它立即返回。

### 5.2 为什么必须先 reset

MPC 接口内部的 `resetRequestedEver_` 初始为 false。若没有先调用 reset 就收到观测，
回调只会打印警告并返回，不会执行优化。

reset 会：

1. 调用 `mpc_.reset()` 清理求解器状态；
2. 把初始 `TargetTrajectories` 写入 ReferenceManager；
3. 清空计时器和发布状态；
4. 允许后续观测触发求解。

MRT 侧的典型调用为：

```cpp
mrt.resetMpcNode(initialTargetTrajectories);
```

它会等待 reset 服务出现，然后异步发送请求。这里“服务已经收到请求”“服务端完成
reset”和“第一条策略已经返回”也是三个不同时间点。需要初始策略的调用者还应等待
`initialPolicyReceived()`。

### 5.3 观测回调的完整调用链

每收到一条观测，`mpcObservationCallback()` 执行：

```text
MpcObservation 消息
  → readObservationMsg()
  → mpc_.run(currentTime, currentState)
  → getPrimalSolution()
  → 复制本次求解所用的 observation 和 target
  → 读取 PerformanceIndex
  → 通知策略发布线程
  → createMpcPolicyMsg()
  → 发布 MpcFlattenedController
```

注意 `mpc_.run()` 当前只显式接收时间和状态。观测消息里的 input 和 mode 会保存在
`CommandData::mpcInitObservation_` 中并随策略发出，但求解器具体怎样使用输入、模式
和参考，取决于上层 OCS2 问题及其同步模块。

### 5.4 发布的策略消息包含什么

`MpcFlattenedController` 包含：

- `init_observation`：本次 MPC 求解的初始观测；
- `plan_target_trajectories`：本次策略对应的目标轨迹；
- `mode_schedule`：优化结果中的模式时序；
- `performance_indices`：求解性能指标；
- `time_trajectory`、`state_trajectory`、`input_trajectory`；
- `post_event_indices`：事件发生后的轨迹索引；
- `controller_type` 和 `data`：展平后的控制器参数。

当前支持两种控制器序列化类型：

- `FEEDFORWARD`；
- `LINEAR`。

如果求解器返回其他 `ControllerType`，创建消息时会抛出异常。

### 5.5 为什么使用独立发布线程

求解完成后，接口先把 `CommandData`、`PrimalSolution` 和 `PerformanceIndex` 复制到
buffer，再通知 `publisherWorker()`。发布线程负责把较大的控制器展平并发送 ROS
消息，从而避免消息序列化长时间占用 MPC 观测回调。

几个对象通过 swap 在求解缓冲区和发布缓冲区之间交换，`bufferMutex_` 保护策略内容，
`publisherMutex_`、条件变量和原子标志负责唤醒及退出。析构或显式调用
`shutdownNode()` 时会通知线程并执行 `join()`。

---

## 6. `MRT_ROS_Interface`：从策略消息到控制循环

### 6.1 启动时创建什么

`launchNodes(node)` 创建：

```text
发布 <prefix>_mpc_observation
订阅 <prefix>_mpc_policy
连接 <prefix>_mpc_reset 服务
```

它最后只调用一次 `spinMRT()`，而 `spinMRT()` 内部是 `spin_some(node_)`，不会永久
阻塞。因此实际控制循环必须周期性调用 `spinMRT()`，或者保证同一个节点已由其他
executor 持续 spin，否则 policy 回调不会执行。

### 6.2 发布当前观测

```cpp
mrt.setCurrentObservation(currentObservation);
```

这个函数先创建消息，再通知独立发布线程。连续调用时系统关注最新观测；如果通信或
求解速度跟不上控制频率，不应假设每一个控制周期的观测都会被 MPC 逐条处理。

### 6.3 接收和还原策略

`mpcPolicyCallback()` 调用 `readPolicyMsg()`，依次恢复：

1. 求解初始观测、目标轨迹和性能指标；
2. 时间、状态和输入轨迹；
3. 模式时序和事件后索引；
4. 根据 `controller_type` 重建 `FeedforwardController` 或 `LinearController`；
5. 调用 `moveToBuffer()` 把完整结果交给 `MRT_BASE`。

读取函数要求 policy 的时间轨迹非空，并检查控制器数据长度。需要特别注意：当前
源码对 state/input 轨迹长度使用 `&&` 判断，只有二者同时与时间轨迹长度不一致时才
抛出该项异常；如果只有一个长度错误，可能继续执行并在后续访问时失败。因此发送端
必须主动保证三条轨迹具有实现所要求的一致长度。控制器类型未知时也会抛出异常。

### 6.4 `updatePolicy()` 和 `evaluatePolicy()` 的边界

正确控制顺序通常是：

```cpp
// 1. 处理 ROS 回调，让新 policy 进入 buffer。
mrt.spinMRT();

// 2. 尝试把 buffer policy 切换成当前 policy。
mrt.updatePolicy();

// 3. 用测量状态对当前 policy 求值。
mrt.evaluatePolicy(time, measuredState,
                   optimizedState, optimizedInput, plannedMode);

// 4. 上层控制器把 optimizedState/optimizedInput 转成执行器命令。
```

`updatePolicy()` 不会重新运行 MPC，`evaluatePolicy()` 也不会通过 ROS 请求一个新策略。
真正的优化发生在另一侧 `MPC_ROS_Interface` 的 `mpc_.run()` 中。

---

## 7. `RosReferenceManager`：ROS 参考输入

典型创建方式为：

```cpp
auto referenceManager =
    RosReferenceManager::create<MyReferenceManager>(topicPrefix, constructorArgs...);

referenceManager->subscribe(node);
```

它支持普通 `rclcpp::Node` 和 `rclcpp_lifecycle::LifecycleNode`。两个重载都订阅：

```text
<prefix>_mode_schedule
<prefix>_mpc_target
```

回调进行消息转换后，分别调用底层 ReferenceManager 的 `setModeSchedule()` 和
`setTargetTrajectories()`。

ReferenceManager 通常还会作为 solver synchronized module 的一部分在求解边界同步
参考数据。ROS 回调何时到达和新参考何时真正进入某次求解并不一定是同一个时刻；应
结合上层 ReferenceManager 和 solver 的 `preSolverRun()` 顺序判断。

---

## 8. 目标轨迹命令组件

### 8.1 `TargetTrajectoriesRosPublisher`

这是最薄的一层封装：把 `TargetTrajectories` 转成消息并发布到
`<prefix>_mpc_target`。它不改变目标、不检查坐标系，也不自动生成轨迹。

### 8.2 `TargetTrajectoriesKeyboardPublisher`

键盘组件从命令行读取一组标量：

1. 缺少的元素补零；
2. 超出的元素忽略；
3. 每一维被限制到对应的正负 `targetCommandLimits`；
4. 获取最近一次 `<prefix>_mpc_observation`；
5. 调用用户提供的 `CommandLineToTargetTrajectories` 回调；
6. 发布生成的目标轨迹。

因此本类只负责读取和限幅，“三个数字代表 $x,y,z$ 还是速度、姿态或关节角”完全由
上层回调决定。调用 `publishKeyboardCommand()` 后会进入循环并等待终端输入，通常应
放在命令节点的主逻辑中，而不是实时控制线程中。

### 8.3 `UnifiedTargetTrajectoriesInteractiveMarker`

该类通过 `IMarkerControl` 同时支持：

- 单臂目标 Marker；
- 双臂左右两个目标 Marker；
- 右键菜单单次发送；
- 定时连续发送；
- 外部手柄和自动定位 wrapper。

Marker 位姿本身仍不是 `TargetTrajectories`。构造类时必须提供转换回调，将目标位置、
四元数以及最近观测转换成机器人模型需要的目标轨迹。

默认 Marker server 名为 `simple_marker`，默认 frame 为 `world`。如果 RViz 中 Marker
存在但位置异常，应先检查 `frameId` 是否能通过 TF 变换到 RViz Fixed Frame。

连续发布定时器周期为：

$$
T_{\mathrm{publish}}=\frac{1}{f_{\mathrm{publish}}}.
$$

因此 `publishRate` 必须为合理的正数。

### 8.4 `JoystickMarkerWrapper`

该 wrapper 固定订阅 `joy`，把摇杆轴和按钮转换为 Marker 的平移、旋转、左右臂切换
和轨迹发送操作。它通过 `IMarkerControl` 工作，不依赖具体 Marker 实现。

关键行为包括：

- 默认禁用，需按配置的右摇杆按钮启用；
- 使用 deadzone 抑制摇杆零点噪声；
- 平移和旋转分别有缩放系数；
- 用上升沿和按钮冷却避免一次按压重复触发；
- 双臂模式可切换当前活动手臂；
- 启用或同步时从 Marker 读取当前姿态，避免突然跳到旧内部状态。

不同手柄的 axes/buttons 编号可能不同，必须核对 `JoystickMapping`，不能假设 Xbox、
PlayStation 和其他手柄具有相同布局。

### 8.5 `MarkerAutoPositionWrapper`

该 wrapper 从末端实际位姿话题自动同步 Marker，支持三种模式：

- `DISABLED`：不自动更新；
- `INITIALIZATION`：只在启动时用末端位姿初始化一次；
- `CONTINUOUS`：持续更新，但收到 MPC observation 后进入 cooldown。

单臂模式只订阅左末端位姿；双臂模式同时订阅左右末端位姿。`maxUpdateFrequency` 控制
最大更新频率，`cooldownDuration` 控制停止收到 MPC observation 后多久恢复自动同步。

若 observation 一直以高频持续到达，连续模式会持续暂停自动位置更新。这一机制用于
防止控制过程中实际末端位姿不断把用户拖动的目标 Marker 拉回当前位置。

---

## 9. `MRT_ROS_Dummy_Loop`：没有真实硬件时测试通信

Dummy loop 用于验证 MPC/MRT 通信和策略，不是实时硬件控制器。启动过程为：

```text
发送 reset 请求
  → 重复发布初始观测
  → 等待 initialPolicyReceived()
  → 选择同步或异步虚拟循环
```

### 9.1 同步模式

当 `mpcDesiredFrequency > 0` 时，虚拟仿真按照指定比例等待对应时间点的新 MPC 策略。
这种模式便于复现实验，但代码也会警告它不代表 MPC 的真实实时频率。

### 9.2 异步模式

当 `mpcDesiredFrequency <= 0` 时，MRT 按 `mrtDesiredFrequency` 前进，MPC 在另一侧尽快
求解。每个循环检查是否有新策略，但不会为了固定 MPC 频率而停住仿真。

### 9.3 状态怎样前进

若 MRT 设置了 rollout，调用：

```cpp
rolloutPolicy(currentTime, currentState, dt, ...);
```

用系统动力学积分。若没有 rollout，则调用 `evaluatePolicy(t+dt, ...)`，直接把策略在
下一时刻的计划状态作为虚拟状态。这后一种方式只是通信/策略回放，不证明真实动力学
能够跟踪该轨迹。

`DummyObserver` 在每个虚拟时间步末尾收到当前 observation、最新 primal solution 和
command。`LoopshapingDummyObserver` 会先把 loop-shaping 状态及策略转换回原系统，
再转发给普通 observer。

---

## 10. SolverObserver ROS 回调

`SolverObserverRosCallbacks` 为 OCS2 `SolverObserver` 创建三类 publisher callback：

- constraint callback；
- Lagrangian metrics callback；
- multiplier callback。

使用者提供：

- 相对于轨迹起点的观察时间 `observingTimePoints`；
- 每个时间点对应的唯一 topic 名；
- `nearest_time` 或 `linear_interpolation` 插值策略。

实际发布时间为：

$$
t_{\mathrm{publish},i}=t_{\mathrm{trajectory},0}+\Delta t_i.
$$

观察时间和 topic 名的数量必须一致，否则创建 callback 时会抛出异常。callback 捕获
publisher 的共享指针副本，使函数返回后 publisher 仍保持有效。

这些回调通常用于观察某个特定 cost/constraint term，不应把高维、很多时间点的数据
无节制地全部发布，否则消息构造和 DDS 通信会增加求解器后的额外开销。

---

## 11. RViz 可视化辅助函数

`VisualizationHelpers` 提供常见消息构造函数：

- Eigen 点、向量、四元数到 ROS 消息；
- sphere、plane、line、arrow Marker；
- 足端接触和接触力 Marker；
- Center of Pressure Marker；
- 支撑足之间的线段集合；
- 批量设置 header 和递增 Marker ID。

Center of Pressure 使用竖直力加权：

$$
p_{\mathrm{CoP}}
=\frac{\sum_i f_{z,i}p_i}{\sum_i f_{z,i}}.
$$

当前实现仅在 $\sum_i f_{z,i}>0$ 时除法；没有接触时会把 Marker 设为近似不可见。
`setInvisible()` 使用 alpha `0.001` 而不是 0，是为了避免 RViz 对全透明 Marker 发出
警告。

这些 helper 只创建消息内容。调用者仍必须设置合适的 `header.frame_id`、时间戳、
namespace、ID，并通过自己的 publisher 发布。

---

## 12. 性能指标绘图与 launch 工具

### 12.1 `multiplot_remap`

`MpcFlattenedController` 已经内嵌 `performance_indices`。`multiplot_remap` 订阅命令行
指定的 policy topic，把该字段单独发布到相对话题 `mpc_performance_indices`，方便绘图
工具订阅。

直接运行示例：

```bash
ros2 run ocs2_ros_interfaces multiplot_remap /legged_robot_mpc_policy
```

Python launch 示例：

```bash
ros2 launch ocs2_ros_interfaces performance_indices.launch.py \
  mpc_policy_topic_name:=/legged_robot_mpc_policy
```

当前 ROS 2 Python launch 只启动 `multiplot_remap`，启动 `rqt_multiplot` 的代码处于注释
状态。需要图形界面时应另行启动并加载 `multiplot/performance_indices.xml`，同时确认
本机安装了兼容的绘图插件。

### 12.2 `ocs2_launch_utils.py`

该文件供其他 OCS2 launch 脚本复用，提供：

- 尝试检测 Pinocchio 版本；
- 构造带用户和 Pinocchio 版本隔离的 CppAD codegen 目录；
- 从 ament index 定位某个包的 `task.info`；
- 定位已安装包中的 `auto_generated` 目录。

默认 codegen 根目录类似：

```text
/tmp/ocs2_<user>_<uid>/<package>/auto_generated/pinocchio-<version>/...
```

可通过环境变量 `OCS2_CODEGEN_DIR` 修改根目录。

---

## 13. 典型启动和运行顺序

一个最小通信系统通常按以下顺序组织：

```text
1. 创建具体机器人 OCP、MPC_BASE 和 ReferenceManager
2. 用 RosReferenceManager 包装并订阅参考话题
3. 启动 MPC_ROS_Interface
4. 在控制端创建并启动 MRT_ROS_Interface
5. 发布初始 TargetTrajectories 或把它放入 reset 请求
6. 调用 mrt.resetMpcNode(initialTarget)
7. 发布初始 observation，等待 initialPolicyReceived()
8. 控制循环持续执行：
     spin callbacks
     → setCurrentObservation()
     → updatePolicy()
     → evaluatePolicy()
     → 转成执行器命令
9. 退出时停止控制循环并让接口析构/join 发布线程
```

伪代码示例：

```cpp
auto node = rclcpp::Node::make_shared("robot_mrt");

ocs2::MRT_ROS_Interface mrt("legged_robot");
mrt.launchNodes(node);
mrt.resetMpcNode(initialTargetTrajectories);

while (rclcpp::ok()) {
  mrt.spinMRT();
  mrt.setCurrentObservation(measuredObservation);

  if (!mrt.initialPolicyReceived()) {
    continue;
  }

  mrt.updatePolicy();
  mrt.evaluatePolicy(measuredObservation.time,
                     measuredObservation.state,
                     optimizedState, optimizedInput, plannedMode);

  // 上层代码：optimizedInput → WBC、关节控制器或其他执行器接口。
}
```

不要把示例中的 `optimizedInput` 直接假设成关节力矩。其布局取决于具体 OCS2 模型，
例如可能包含接触力、关节速度或其他优化变量。

---

## 14. 线程、实时性和数据所有权

### 14.1 ROS 回调不是硬实时线程

消息转换、Eigen 内存分配、控制器展平/还原和 DDS 发布都可能分配内存或阻塞。因此
本包提供的是 ROS 通信层，不应把它理解成硬实时执行器接口。

### 14.2 策略和观测使用缓冲区

MPC 和 MRT 两侧都用 buffer 隔离通信回调与主要计算：

- MPC：求解结果先复制到 buffer，再由发布线程序列化；
- MRT：policy 回调先反序列化到 buffer，再由 `updatePolicy()` 切换。

这避免控制循环直接读写一个正在被 ROS 回调修改的策略对象。

### 14.3 callback 必须被 executor 驱动

若没有调用 `spin()`、`spin_some()`，或者没有把节点加入外部 executor，以下现象都会
发生：

- MRT 观测 publisher 可以发送消息，但收不到 policy callback；
- ReferenceManager 收不到新 target；
- 键盘和 Marker 组件一直使用默认构造的旧 observation；
- reset 的异步响应得不到处理。

控制器若已有自己的 executor，应明确由谁负责 spin 同一个 node，避免重复把 node
加入两个 executor。

---

## 15. 常见错误与排查顺序

### 15.1 MPC 一直提示需要 reset

确认 `<prefix>_mpc_reset` 服务名完全一致，并检查 reset 请求是否真的到达服务端。
只发布 observation 不会自动初始化 MPC。

### 15.2 observation 有数据，但没有 policy

按以下顺序检查：

1. MPC 是否完成 reset；
2. 两侧 `topicPrefix` 是否完全一致；
3. MPC 节点是否正在 spin；
4. `mpc_.run()` 是否返回 true；
5. 求解线程是否抛出异常；
6. `<prefix>_mpc_policy` 是否真的发布；
7. solution time window 是否短于平均 MPC 延迟。

### 15.3 收到了 policy，但控制命令不变

确认控制循环在处理回调后调用了 `updatePolicy()`，随后才调用 `evaluatePolicy()`。
还要检查求值使用的 time/state 是否与策略时间范围和状态语义一致。

### 15.4 发布 target 后 MPC 仍使用旧目标

确认 `RosReferenceManager::subscribe(node)` 已调用，并检查：

```bash
ros2 topic info /legged_robot_mpc_target --verbose
```

即使 ROS 回调已经收到 target，新参考也可能在 solver 的下一个同步边界才生效。

### 15.5 policy 反序列化报长度或类型错误

检查发送端和接收端是否使用同一版本的 `ocs2_msgs` 和控制器实现。不能只检查 topic
类型名；控制器展平格式、轨迹长度和 `controller_type` 也必须匹配。

### 15.6 Marker 显示但发送出的目标错误

分别检查：

- Marker `frameId` 与目标转换回调所假设的坐标系；
- 四元数顺序是否为 Eigen 构造要求的 $(w,x,y,z)$；
- 回调读取的 `latestObservation_` 是否已经更新；
- 单臂/双臂回调是否与当前模式一致；
- 目标状态布局是否与机器人 ReferenceManager 一致。

### 15.7 手柄无响应或按键错乱

先用 `ros2 topic echo /joy` 检查 axes/buttons 实际编号，再修改 `JoystickMapping`。还要
确认 wrapper 已启用、deadzone 和缩放合理。

当前源码直接使用 `sensor_msgs/msg/Joy`，但本目录的 `CMakeLists.txt` 和 `package.xml`
未显式声明 `sensor_msgs`。若独立构建时出现 `sensor_msgs` 头文件或链接依赖错误，应
把它作为该包的直接依赖补入，而不是依赖其他包偶然传递。

### 15.8 RViz Marker 看不到

检查 publisher、topic、Marker alpha、frame ID、时间戳和 TF。`setInvisible()` 会把
alpha 设成 `0.001`，此时消息存在但肉眼基本不可见。

---

## 16. 推荐源码阅读顺序

初次阅读建议按数据流，而不是按文件名字母顺序：

1. `common/RosMsgConversions.h/.cpp`：理解 OCS2 对象怎样进入 ROS 消息；
2. `mrt/MRT_ROS_Interface.cpp`：理解观测发布、策略接收和 buffer；
3. `mpc/MPC_ROS_Interface.cpp`：理解观测怎样触发求解和 policy 发布；
4. `synchronized_module/RosReferenceManager.cpp`：理解 target 和 mode schedule；
5. OCS2 `MRT_BASE`：理解 `moveToBuffer()`、`updatePolicy()`、`evaluatePolicy()`；
6. `mrt/MRT_ROS_Dummy_Loop.cpp`：观察完整通信闭环；
7. `command/TargetTrajectoriesRosPublisher.cpp` 和键盘组件；
8. `command/UnifiedTargetTrajectoriesInteractiveMarker.cpp` 及两个 wrapper；
9. `synchronized_module/SolverObserverRosCallbacks.cpp`；
10. `visualization/VisualizationHelpers.h/.cpp` 和 `multiplot_remap`。

---

## 17. 构建、运行与检查

在工作空间根目录执行：

```bash
cd /home/ganhe/project/ocs2_ros2_ws

colcon build --symlink-install --packages-up-to ocs2_ros_interfaces
source install/setup.bash
```

检查接口是否连通：

```bash
ros2 topic list | grep mpc
ros2 service list | grep mpc_reset
ros2 topic info /legged_robot_mpc_observation --verbose
ros2 topic info /legged_robot_mpc_policy --verbose
```

运行性能指标转发：

```bash
ros2 run ocs2_ros_interfaces multiplot_remap /legged_robot_mpc_policy
ros2 topic echo /mpc_performance_indices
```

`test_custom_callback_queue` 当前由 CMake 构建成普通可执行程序，但没有通过
`ament_add_gtest()` 或 `add_test()` 注册为 `colcon test` 测试。它演示
`MultiThreadedExecutor`、callback group 和 publisher/subscriber，不应把
`colcon test` 没有运行它误认为这条通信路径已被测试。

---

## 18. 总结

这组接口的核心可以压缩为六句话：

1. `RosMsgConversions` 只转换数据表示，不解释机器人状态语义；
2. MRT 发布当前观测，MPC 接收观测并重新求解；
3. MPC 把完整轨迹和控制器展平为 policy 消息，MRT 再将其还原；
4. policy 回调只更新 buffer，控制循环必须调用 `updatePolicy()` 才会使用新策略；
5. 目标轨迹通常由 `RosReferenceManager` 订阅，而不是由 `MPC_ROS_Interface` 直接订阅；
6. Dummy loop、SolverObserver、Marker 和可视化工具用于测试、命令及诊断，不替代真实
   状态估计、动力学闭环或执行器接口。

遇到问题时优先沿下面的数据边界逐层确认：

```text
topicPrefix 和 ROS graph
  → reset 是否完成
  → observation 的时间、维数和语义
  → MPC 是否真正运行并生成策略
  → policy 是否成功序列化/反序列化
  → MRT callback 是否被 spin
  → updatePolicy() 是否切换成功
  → evaluatePolicy() 的时间和状态是否正确
  → 上层控制器是否正确解释 optimized input
```
