# ocs2_anymal_models

ANYmal 的**刚体模型层**。本包不求解 MPC，也不发关节力矩。它只把 URDF 变成
switched-model 能调用的运动学、质心惯量和逆运动学。

```
URDF + frame_declaration.info
        │
        ▼
ocs2_anymal_models              ← 本包
  FrameDeclaration              哪个 link 是 base / 髋 / 膝 / 足
  QuadrupedPinocchioMapping     Pinocchio 关节序 ↔ 12 维 OCS2 关节向量
  QuadrupedKinematics           足端位置 / Jacobian / 碰撞球（机体系）
  QuadrupedCom                  质量、质心、浮基加速度
  QuadrupedInverseKinematics    足端位置 → 三关节角
        │
        ▼
ocs2_anymal_mpc / loopshaping_mpc   ← 真正做最优控制
```

Since the [anymal_c package](https://github.com/ANYbotics/anymal_c_simple_description) doesn't have ros2 version yet, please don't used the "camel" option.

This package provide a visualization of the quadruped robot, in the rviz you can adjust the parameter and check robot configuration.

![image-20240806093456198](../../../.images/anymal_model.png)

* build command
```bash
colcon build --packages-up-to ocs2_anymal_models --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

* launch command
```bash
ros2 launch ocs2_anymal_models visualize.launch.py
```

默认 `robot_name:=anymal_c`，URDF 来自 `ocs2_robotic_assets`。这只开
`robot_state_publisher` + `joint_state_publisher_gui` + RViz，**不会**启动 MPC。

---

## 新手需要先记住的几个概念

### 1. 12 维关节向量的顺序是写死的

```
q_joint = [ LF(HAA,HFE,KFE), RF(...), LH(...), RH(...) ]
```

URDF 里的关节出现顺序可以不同。Camel 的 Pinocchio 顺序实测是 LF, LH, RF, RH，
所以 RF 和 LH 必须经 `QuadrupedPinocchioMapping` 对调。不要假设「URDF 顺序 =
OCS2 顺序」。

### 2. FrameDeclaration 做什么

它是一份「名字对照表」，告诉代码：

| 字段 | 含义 |
| --- | --- |
| `root` | 机身 frame，通常 `base` |
| `left_front.root / tip / joints` | 左前髋、足端、HAA-HFE-KFE |
| `collisions` | 挂在 KFE 上的近似碰撞球 |

文件：`urdf/frame_declaration_anymal_c.info`。MPC 包里还有一份相同内容的
`config/c_series/frame_declaration.info`。

### 3. 运动学在哪个坐标系

`QuadrupedKinematics` 用的是**固定基** Pinocchio 模型：浮基钉在原点，所以
返回的位置、速度、Jacobian 都在**机体系**。Jacobian 行序是 OCS2 的
`[角速度; 线速度]`，不是 Pinocchio 默认的 `[线; 角]`。

`QuadrupedCom` 相反，用带 **free-flyer** 的模型（q 含位置 + 四元数 + 12 关节）。

### 4. 解析 IK 不是迭代的

构造时在零位量出三段腿长，之后 `足端位置 → 关节角` 是闭式解。每条腿必须正好
3 个关节。速度 IK 是阻尼最小二乘，接近奇异时靠 `damping` 正则化。

---

## 源文件怎么读

| 文件 | 作用 |
| --- | --- |
| `AnymalModels.cpp` | 按名字/路径选出模型工厂 |
| `FrameDeclaration` | 读 `.info`，拼 12 个关节名 |
| `QuadrupedPinocchioMapping` | 足序和 frame id 缓存 |
| `QuadrupedKinematics` | 正运动学 |
| `QuadrupedCom` | 质心 + 浮基加速度 |
| `QuadrupedInverseKinematics` | 解析 IK |
| `DynamicsHelpers.h` | AD 友好的对称惯量求解 |
| `test/camel/AnymalCamel*` | 旧 RobCoGen 实现，给 Pinocchio 当对照，不是运行时路径 |

`test/camel/generated/` 是自动生成代码，不要改。
