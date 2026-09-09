# ocs2_switched_model_interface

与 URDF 无关的**四足 OCP 内核**。

本包不读机器人描述文件，也不求解 MPC。它只规定四足 switched-model 共用的

- 状态 / 输入怎么排（各 24 维）
- 接触模式怎么编码（0–15）
- 步态怎么表示、怎么调度
- 质心 + 运动学动力学怎么写（CppAD）
- 解析 IK、ROS 消息怎么转

具体惯性、腿长、雅可比由 `ocs2_anymal_models` 等包实现 `ComModelBase` / `KinematicsModelBase`。

```
键盘 / 地形 / 机器人模型
        │
        ▼
ocs2_switched_model_interface     ← 本包：OCP 内核
  core        状态布局、旋转、运动学接口
  logic       步态、模式调度
  dynamics    ẋ = f(x, u, p)
        │
        ▼
ocs2_anymal_mpc                   ← 真正做最优控制
```

---

## 新手需要先记住的几个概念

### 1. 状态定义（各 24 维）

来自 `core/SwitchedModel.h`：

```
state  = [ eulerXYZ(3),  p_world(3),  ω_base(3),  v_base(3),  q_joint(12) ]
input  = [ λ_base(4×3),  q̇_joint(12) ]
```

- 腿顺序固定为 **LF, RF, LH, RH**（左前、右前、左后、右后），索引 0, 1, 2, 3。
- 每条腿 3 个关节：**HAA, HFE, KFE**。`q_joint` 按腿拼接成 12 维。
- 接触力 `λ` 在 **机体系**；位置 `p` 在 **世界系（Origin）**；速度 `ω, v` 在机体系。
- Euler 角是 **XYZ 内旋**（先绕世界 X 滚转，再绕新 Y 俯仰，再绕新 Z 偏航），单位 rad。
- `contact_flag_t` 是 4 个 bool，`true` = 着地。用 `getBasePose` / `getJointPositions` 等 getter 切片，不要手写下标。

### 2. 接触模式是一个 0–15 的整数

四条腿各占 1 bit，高位在左：

```
mode = LF*8 + RF*4 + LH*2 + RH*1
```

| 名字 | 数值 | 含义 |
| --- | --- | --- |
| `FLY` | 0 | 四脚腾空 |
| `RF_LH` | 6 | 对角小跑的一组支撑 |
| `LF_RH` | 9 | 对角小跑的另一组支撑 |
| `STANCE` | 15 | 四足全着地 |

`gait.info` 里写名字，CSV / 接触传感器写 0/1 标志，`MotionPhaseDefinition.h` 负责互转。

### 3. Gait vs ModeSequenceTemplate

两种周期表示，内容一样，时钟不一样：

- **`ModeSequenceTemplate`**：给人看、给键盘 / `gait.info` 用。绝对切换时刻（秒）+ 模式序列。`switchingTimes` 长度比 `modeSequence` 多 1：第一个是 `0`，最后一个是周期时长 `T`。
- **`Gait`**：给 MPC 内部用。周期时长 `duration` + 归一化相位。`eventPhases` 全部落在开区间 **(0, 1)**，不含两端；`modeSequence` 比 `eventPhases` **多一个**。合法相位是 `[0, 1)`，`1.0` 非法。

`toGait()` 丢掉两端的 0 和 T，把中间时刻除以 T。键盘选步态走第一种；调度器、动力学、提前触地走第二种。

运行时真正排队的是 `GaitSchedule`：当前时间 + 当前相位 + 一串待执行的 `Gait`。末尾步态会隐式循环，直到被新命令截断。

---

## 子目录地图

下面是每个目录的职责。源码注释在对应头文件里。

| 目录 | 作用 |
| --- | --- |
| `core/` | 状态维数、腿序、旋转、质心/运动学/IK 接口、预计算缓存、力矩静力学近似。从这里开始读。 |
| `logic/` | 步态、模板、调度队列、提前触地、ROS 收步态、单腿接触时间段、参考管理器。 |
| `dynamics/` | 质心+运动学流映射 `ẋ=f(x,u,p)`，CppAD 生成导数。外力参数 6 维。 |
| `initialization/` | MPC 第一次迭代的输入猜测：着地腿均分重力，状态不往前积。 |
| `analytical_inverse_kinematics/` | 单腿解析 IK：机体系足端位置 → [HAA, HFE, KFE]，超出工作空间会先裁剪。 |
| `ros_msg_conversions/` | `Gait` / `GaitSequence` ↔ ROS 2 消息，字段一一对应，不做单位换算。 |
| `cost/` | 跟踪代价、落脚软约束、摩擦锥代价、碰撞回避、关节力矩限位。权重在 `task.info`。 |
| `constraint/` | 硬/软约束：摆动腿零力、摩擦锥、足端法向跟踪、末端速度。着地相由模式调度决定是否激活。 |
| `foot_planner/` | 按单腿接触时间段生成摆动样条（抬腿高度、触地速度），并给出落脚凸多边形约束。 |
| `terrain/` | 局部地面：平面、凸多边形、符号距离场。摆动规划和落脚代价都查询这里。 |

建议阅读顺序：`SwitchedModel.h` → `MotionPhaseDefinition.h` → `Gait.h` → `GaitSchedule.h` → `ComKinoSystemDynamicsAd.h`。

---

## 测试

`BUILD_TESTING` 打开时会编若干 gtest。本包已加文件头说明的是：

- `test/core/testRotation.cpp`：旋转矩阵、旋向量、雅可比、欧拉角速率
- `test/logic/`：Gait 合法性、相位推进、调度队列、单腿时间段、提前触地

代价、约束、摆动、地形测试的说明写在对应 `test/` 子目录文件头。
