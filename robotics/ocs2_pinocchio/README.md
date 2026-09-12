# OCS2 Pinocchio 机器人建模模块说明

本文档说明 `ocs2_pinocchio` 目录下各功能包的职责、数学原理、数据流、主要类、
正确调用顺序以及常见错误。它面向第一次接触 OCS2 和 Pinocchio 的读者，也可作为
排查运动学、质心动力学和碰撞约束问题时的索引。

这个目录不是一个单独的 ROS 2 节点，而是由 5 个相互配合的库组成：

- [`ocs2_pinocchio_interface`](ocs2_pinocchio_interface)：URDF、Pinocchio 模型、
  运动学以及 OCS2/Pinocchio 状态映射的基础层；
- [`ocs2_centroidal_model`](ocs2_centroidal_model)：浮动基机器人质心动力学模型；
- [`ocs2_self_collision`](ocs2_self_collision)：几何体距离、自碰撞约束及其导数；
- [`ocs2_sphere_approximation`](ocs2_sphere_approximation)：用球集合近似碰撞几何体；
- [`ocs2_self_collision_visualization`](ocs2_self_collision_visualization)：把碰撞体最近点
  和距离发布成 RViz Marker。

---

## 1. 这个模块解决什么问题

OCS2 优化器使用抽象的状态 $x$ 和输入 $u$。但机器人真正的运动学、动力学与碰撞
计算通常需要 Pinocchio 的广义位置 $q$、广义速度 $v$ 和机器人模型。因此本模块
主要负责以下转换链：

```text
URDF
  │
  ▼
Pinocchio Model（机器人结构和常量）
  │
  ├── OCS2 state/input mapping：x,u ──► q,v
  │
  ▼
Pinocchio Data（当前 q,v 下的计算缓存）
  │
  ├── 末端位置、速度、姿态和 Jacobian
  ├── 质心动量矩阵与质心动力学
  ├── 碰撞几何体间的最近距离
  └── 碰撞球中心位置和 Jacobian
             │
             ▼
       OCS2 的动力学、代价与约束
       f(x,u), h(x,u), d()/dx, d()/du
```

简而言之：**Pinocchio 负责机器人模型计算，mapping 负责解释 OCS2 向量的含义，
本目录中的类负责把计算结果包装成 OCS2 能使用的接口。**

---

## 2. 阅读代码前必须理解的 Pinocchio 概念

### 2.1 `Model` 与 `Data` 的区别

`pinocchio::Model` 保存基本不随机器人当前状态变化的信息，例如：

- 关节树结构、关节名称与自由度；
- 刚体质量、惯量和关节固定变换；
- frame 与 joint 的拓扑关系；
- `nq`、`nv` 等模型尺寸。

`pinocchio::Data` 保存一次具体计算产生的中间结果，例如：

- 各关节在世界坐标系下的位姿 `oMi`；
- 各 frame 的位姿 `oMf`；
- 关节和 frame Jacobian；
- 质心位置、质心动量矩阵及其导数。

本仓库的 `PinocchioInterfaceTpl`(Tpl:Template) 复制时会共享只读 `Model`，但为每个副本创建独立的
`Data`。这样既避免重复存储大模型，又防止两个优化计算互相覆盖运行时缓存。

> 重要：`Data` 不是输入一个 $q$ 就自动更新的数据库。调用查询函数之前，调用者必须
> 先执行对应的 Pinocchio 算法。若遗漏更新，程序可能不报错，却会读取上一次状态的旧值。

### 2.2 `q`、`v`、`nq` 与 `nv`

- $q \in \mathbb{R}^{n_q}$：Pinocchio 的广义位置；
- $v \in \mathbb{R}^{n_v}$：位于配置流形切空间中的广义速度；
- 对普通转动或移动关节，一般一个关节在 $q$ 和 $v$ 中各占一个元素；
- 对四元数自由浮动基，$n_q$ 和 $n_v$ 可能不同；
- 本目录的质心模型使用“平移 + ZYX 欧拉角”复合根关节，因此浮动基位置部分占
  6 个广义坐标，而不是 Pinocchio `JointModelFreeFlyer` 的 7 维四元数配置（q_ff = [ x, y, z,  qx, qy, qz, qw ]）。

不能仅凭向量长度猜测排列顺序。应同时检查模型采用的根关节类型、mapping 实现以及
下游函数要求的坐标系。

### 2.3 Joint、Frame 与 GeometryObject

- **Joint** 是运动树中的自由度节点；
- **Frame** 是附着在 joint 上的命名坐标系，URDF link、固定关节、传感器或操作点都
  可以表现为 frame；
- **GeometryObject** 是视觉或碰撞几何体，它附着到某个 parent joint/frame。

末端运动学通常查询 frame；自碰撞与球体近似查询 GeometryObject；二者最后都依赖
joint 的运动学结果。

### 2.4 本仓库中的空间向量排列

本目录相关运动学代码按下面的 6 维顺序使用 Jacobian：

$$
\begin{bmatrix}
\text{线速度或位置部分} & (3\text{维}) \\
\text{角速度或旋转部分} & (3\text{维})
\end{bmatrix}
$$

代码通常选择 `pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED`：原点跟随目标
joint/frame，但三个坐标轴与世界坐标系对齐。它适合直接构造世界系的位置误差和
速度误差。（其实就是这个坐标系相对于世界坐标系发生了位移但没有旋转）

### 2.5 自动微分（Automatic Differentiation）是什么

OCS2 的 SQP、DDP 等优化算法不仅要计算动力学、代价和约束的函数值，还需要它们
对状态和输入的一阶导数。例如，对连续动力学

$$
\dot{x} = f(x,u)
$$

优化器通常还需要当前工作点附近的线性化：

$$
\delta\dot{x} \approx A\,\delta x + B\,\delta u,
\qquad
A = \frac{\partial f}{\partial x},\quad
B = \frac{\partial f}{\partial u}.
$$

自动微分的核心思想是：**让程序在计算函数值的同时，按照链式法则精确传播每一步
运算的导数。** 这里的“精确”是指在浮点数舍入误差范围内得到所编写计算过程的
导数，而不是用一个很小的扰动去近似斜率。

以简单函数为例：

$$
y = \sin(x_1x_2)
$$

程序可把它拆成两步计算：

$$
z = x_1x_2,
\qquad
y = \sin(z).
$$

自动微分记录这张计算图，再逐步应用局部导数：

$$
\frac{\partial z}{\partial x_1}=x_2,\qquad
\frac{\partial z}{\partial x_2}=x_1,\qquad
\frac{\partial y}{\partial z}=\cos(z),
$$

$$
\frac{\partial y}{\partial x_1}=\cos(x_1x_2)x_2,\qquad
\frac{\partial y}{\partial x_2}=\cos(x_1x_2)x_1.
$$

它与另外两种常见求导方式不同：

- **有限差分（numerical differentiation）**：分别计算 `f(x+eps)` 和
  `f(x-eps)` 来估计斜率；实现简单，但结果受步长、尺度和浮点消减误差影响，而且
  每个输入方向通常都要额外求值；
- **符号微分（symbolic differentiation）**：先操作完整数学表达式，生成新的导数
  表达式；形式直观，但复杂机器人模型的表达式可能迅速膨胀；
- **自动微分（automatic differentiation）**：对程序实际执行的加、乘、`sin`、
  矩阵运算等基本操作逐项使用链式法则；不要求人工展开完整公式，也不通过扰动近似
  导数。

#### 前向模式与反向模式

设函数为 $y=f(z)$，输入维数是 $n$，输出维数是 $m$：

- 前向模式沿计算方向传播“某个输入方向如何影响所有中间量”，一次传播适合得到
  Jacobian 的一列；输入维数较小时通常更合适；
- 反向模式先完成函数计算，再从输出向输入反传“某个输出如何依赖所有中间量”，
  一次反传适合得到 Jacobian 的一行；标量代价这类 $m \ll n$ 的问题尤其受益；
- 实际 AD 库可根据接口和问题尺寸采用前向、反向或组合策略。使用者通常只需声明
  哪些量是自变量，并向生成模型请求函数值或 Jacobian。

#### CppAD 在本目录中的工作方式

本目录用 `ad_scalar_t`（CppAD 标量）替换普通 `double` 来执行同一套 Pinocchio/OCS2
计算。一次典型过程可理解为：

1. 声明 AD 自变量 $z=[x;u]$；
2. 用 AD 标量执行函数 $y=f(z,p)$；
3. CppAD 记录运算和依赖关系，得到计算图（tape）；
4. CppADCodeGen 生成并编译代码，得到可复用的动态库；
5. MPC 运行时传入普通数值，计算 $y$ 和 $\partial y/\partial z$。

其中 $z$ 是需要求导的变量，$p$ 是只参与本次计算、但不作为求导对象的参数。例如末端
姿态误差模型会对状态 $x$ 求导，而把参考四元数作为参数传入。因此模型返回的是
“当前参考姿态固定时，误差对状态的导数”，不会额外产生参考四元数对应的 Jacobian
列。

CppAD 求得的是**被录制程序的导数**，所以还要注意以下边界：

- AD 不会检查物理语义。关节顺序、坐标系、Euler 角约定或状态映射错误时，它仍会
  忠实地对错误的函数求导；
- 普通的 `if/else` 通常只会录下录制时实际经过的分支。若运行时可能跨越分支，应
  使用 AD 库支持的条件表达式，或重新设计成适合求导的光滑函数；
- `abs` 的零点、碰撞最近特征切换、接触模式切换等位置本来就不可微或不光滑，AD
  不能凭空产生一个全局光滑的导数；
- 修改 URDF、变量维数、frame 列表或函数表达式后，原来的计算图和生成库可能已经
  失效，需要换模型名或重新编译；
- AD 能减少手推链式法则的工作量，但生成模型前仍应先验证普通函数值，并用解析
  Jacobian 或中心有限差分在光滑工作点交叉检查导数。

后文 4.6、5.9、6.4 和 7.5 分别给出自动微分在末端运动学、质心动力学、自碰撞和
碰撞球运动学中的具体用法；第 10 节说明何时选择解析导数或 CppAD。

---

## 3. 功能包依赖和职责边界

```text
ocs2_core + ocs2_robotic_tools + Pinocchio + URDF
                       │
                       ▼
             ocs2_pinocchio_interface
                 │              │
                 ▼              ▼
       ocs2_centroidal_model   ocs2_self_collision
                 │              │
                 │              └──► ocs2_self_collision_visualization
                 │
                 └──────────────► 上层机器人 MPC 包

ocs2_pinocchio_interface ──► ocs2_sphere_approximation
```

基础接口包不决定某台机器人的 OCS2 状态布局。具体机器人必须通过
`PinocchioStateInputMapping` 的派生类明确给出 `x,u ↔ q,v` 的关系。

---

## 4. `ocs2_pinocchio_interface`：基础接口与末端运动学

### 4.1 `PinocchioInterfaceTpl`

主要头文件：

- `include/ocs2_pinocchio_interface/PinocchioInterface.h`
- `include/ocs2_pinocchio_interface/implementation/PinocchioInterface.h`

常用类型：

```cpp
using PinocchioInterface = PinocchioInterfaceTpl<scalar_t>;       // double
using PinocchioInterfaceCppAd = PinocchioInterfaceTpl<ad_scalar_t>; // CppAD
```

接口内部保存：

- `shared_ptr<const Model>`：可在多个接口副本间共享的只读模型；
- `unique_ptr<Data>`：每个接口独享的运行时数据；
- 可选的 `urdf::ModelInterface`；
- 可选的原始 URDF XML 字符串。

原始 XML 很重要：碰撞与球体近似模块需要再次从 URDF 构造
`pinocchio::GeometryModel`。如果只用已经解析的 URDF tree 或直接用 Pinocchio
`Model` 构造接口，XML 可能为空，此时这些几何模块无法重建碰撞模型并会抛出异常。

`toCppAd()` 把 double 模型转换为 AD 标量模型，并为其重新分配 AD 类型的 `Data`。
它只转换机器人模型结构和常量，不会把当前 double `Data` 中的缓存状态复制过去。

### 4.2 从 URDF 创建接口

工厂函数位于 `include/ocs2_pinocchio_interface/urdf.h`：

```cpp
#include <ocs2_pinocchio_interface/urdf.h>

const std::string urdfFile = "/absolute/path/to/robot.urdf";

// 不传 rootJoint：固定基模型。
ocs2::PinocchioInterface fixedBase =
    ocs2::getPinocchioInterfaceFromUrdfFile(urdfFile);
```

也可传入自定义根关节来构造浮动基模型。质心模型提供的工厂函数会使用平移关节和
ZYX 球关节构成 6 自由度根关节。

可用下面的输出检查模型尺寸、joint ID 和 frame ID：

```cpp
std::cout << pinocchioInterface << std::endl;
```

这一步只打印结构，不会执行正运动学。

### 4.3 为什么需要 `PinocchioStateInputMapping`

OCS2 可以自由定义状态，例如把“归一化质心动量”放在前 6 维；Pinocchio 却只认识
它自身的 $q,v$。因此抽象类要求机器人实现三个核心函数：

```text
getPinocchioJointPosition(x)       -> q
getPinocchioJointVelocity(x, u)    -> v
getOcs2Jacobian(x, Jq, Jv)         -> dfdx, dfdu
```

假设某个机器人函数写成 $y=g(q,v)$，Pinocchio 给出了

$$
J_q = \frac{\partial g}{\partial q},
\qquad
J_v = \frac{\partial g}{\partial v}.
$$

mapping 根据链式法则把它转换为优化器所需的

$$
\frac{\partial g}{\partial x}
=J_q\frac{\partial q}{\partial x}
+J_v\frac{\partial v}{\partial x},
\qquad
\frac{\partial g}{\partial u}
=J_q\frac{\partial q}{\partial u}
+J_v\frac{\partial v}{\partial u}.
$$

因此 mapping 不只是“重新排列向量”，它还决定导数如何从 Pinocchio 坐标传播到
OCS2 坐标。质心模型的 mapping 甚至要使用当前质心动量矩阵，调用前还需通过
`setPinocchioInterface()` 提供已更新的接口。

### 4.4 数值末端运动学

`PinocchioEndEffectorKinematics` 实现 OCS2 的 `EndEffectorKinematics` 接口，可计算
多个末端 frame 的：

- 世界系位置；
- 世界系线速度；
- 相对参考四元数的三维姿态误差；
- 上述量对 OCS2 $x,u$ 的一阶近似。

典型调用顺序如下：

```cpp
const auto q = mapping.getPinocchioJointPosition(x);
const auto v = mapping.getPinocchioJointVelocity(x, u);

auto& model = pinocchioInterface.getModel();
auto& data = pinocchioInterface.getData();

pinocchio::forwardKinematics(model, data, q, v);
pinocchio::updateFramePlacements(model, data);
pinocchio::computeJointJacobians(model, data, q);

kinematics.setPinocchioInterface(pinocchioInterface);
const auto positions = kinematics.getPosition(x);
const auto positionLinearization =
    kinematics.getPositionLinearApproximation(x);
```

不同查询依赖的缓存并不完全相同：

- 位置：`forwardKinematics(q)` + `updateFramePlacements()`；
- 速度：`forwardKinematics(q,v)`；
- 位置或姿态的一阶近似：还要 `computeJointJacobians()`；
- 速度的一阶近似：要 `computeForwardKinematicsDerivatives(q,v,a)`。

在 OCS2 的实际 MPC 中，这些更新常由 `PreComputation` 统一执行，查询类只读取缓存。
这样同一个采样点的动力学、约束和代价能够复用 Pinocchio 计算。

### 4.5 位置 Jacobian 为什么要平移

Pinocchio 先得到 parent joint 原点的 Jacobian。若目标点相对 joint 原点的世界系偏移
为 `r`，则该点的线速度为

$$
v_{\mathrm{point}}
=v_{\mathrm{joint}}+\omega_{\mathrm{joint}}\times r.
$$

使用反对称矩阵 $[r]_{\times}$，代码中的位置 Jacobian 写成

$$
J_{\mathrm{point}}
=J_{\mathrm{linear}}-[r]_{\times}J_{\mathrm{angular}}.
$$

这是因为 $\omega\times r=-r\times\omega=-[r]_{\times}\omega$。自碰撞最近点 Jacobian和碰撞球
中心 Jacobian也使用同一个原理。

### 4.6 CppAD 末端运动学

`PinocchioEndEffectorKinematicsCppAd` 在构造时记录计算图并生成动态库，默认生成目录
通常为 `/tmp/ocs2`。运行时可快速获得函数值和 Jacobian。

它会分别记录：

- $\mathrm{position}(x)$；
- $\mathrm{velocity}(x,u)$；
- $\mathrm{orientationError}(x,\mathrm{referenceQuaternion})$。

参考四元数作为 CppAD 参数传入，不作为求导变量。对于需要额外更新 Pinocchio
缓存的 mapping（例如质心 mapping），构造函数支持 update callback。

`recompileLibraries=true` 会重新生成并编译模型；设为 `false` 时尝试加载同名现有
模型。修改 URDF、状态维数、frame 列表或函数表达式后，不应继续复用旧动态库。

---

## 5. `ocs2_centroidal_model`：质心动力学

### 5.1 为什么使用质心模型

完整刚体动力学以关节力矩和加速度为核心，维数较高。质心动力学关注机器人整体的
线动量、角动量以及外部接触 wrench，特别适合腿式机器人 MPC：优化器先决定身体
和接触力如何运动，再由下游全身控制或关节跟踪实现。

该包支持：

```cpp
enum class CentroidalModelType {
  FullCentroidalDynamics,
  SingleRigidBodyDynamics
};
```

### 5.2 浮动基根关节和广义坐标

工厂函数创建如下根关节：

```text
世界 ── Translation(3) ── SphericalZYX(3) ── 机器人本体关节
```

因此

$$
q=
\begin{bmatrix}
p_{\mathrm{base}} \\
\theta_{\mathrm{base}}^{\mathrm{ZYX}} \\
q_{\mathrm{joint}}
\end{bmatrix},
\qquad
n_q=6+n_a.
$$

这里的姿态是 ZYX 欧拉角表示，不是四元数。欧拉角导数也不等于角速度，代码通过
角速度映射矩阵在二者之间转换。

工厂还可以按关节名称筛选模型。未选中的关节会被固定；mimic joint 也会被检测并
固定，以保证优化模型自由度与控制接口一致。

### 5.3 `CentroidalModelInfo`

`CentroidalModelInfo` 保存整个质心模型共用的尺寸和常量：

- 3-DoF、6-DoF 接触数量；
- 末端 frame 索引；
- 广义坐标数与驱动关节数；
- `stateDim` 和 `inputDim`；
- 机器人总质量；
- nominal configuration；
- SRBD 使用的名义质心惯量和名义 CoM 到 base 的向量。

末端索引排列固定为：先列出全部 3-DoF 接触，再列出全部 6-DoF 接触。接触力和
力矩的输入排列必须与该顺序保持一致。

### 5.4 状态向量的精确布局

令驱动关节数为 $n_a$，则状态为

$$
x=
\begin{bmatrix}
h_{\mathrm{linear}}/m \\
h_{\mathrm{angular}}/m \\
p_{\mathrm{base}} \\
\theta_{\mathrm{base}}^{\mathrm{ZYX}} \\
q_{\mathrm{joint}}
\end{bmatrix},
$$

其中各分块维数依次为 $3,3,3,3,n_a$。

因此

$$
\mathrm{stateDim}=12+n_a=n_q+6.
$$

前 6 维不是 base 速度，而是除以机器人总质量 `m` 后的质心动量：

$$
\bar{h}=\frac{h}{m}.
$$

线动量除以质量后量纲等价于速度；角动量也同样除以质量，但它仍然是角动量状态，
不能直接当作 base 角速度使用。

### 5.5 输入向量的精确布局

令 3-DoF 接触数为 $n_3$，6-DoF 接触数为 $n_6$，则输入为

$$
u=
\begin{bmatrix}
f_0^{\mathrm{3DoF}} \\
\vdots \\
f_{n_3-1}^{\mathrm{3DoF}} \\
f_0^{\mathrm{6DoF}} \\
\tau_0^{\mathrm{6DoF}} \\
\vdots \\
f_{n_6-1}^{\mathrm{6DoF}} \\
\tau_{n_6-1}^{\mathrm{6DoF}} \\
v_{\mathrm{joint}}
\end{bmatrix}.
$$

其中 3-DoF 接触力为 3 维，6-DoF 接触的力和力矩各为 3 维，关节速度为 $n_a$ 维。

因此

$$
\mathrm{inputDim}=3n_3+6n_6+n_a.
$$

接触力和接触力矩按世界坐标系表达。推荐始终使用 `AccessHelperFunctions.h` 中的
`getContactForces()`、`getContactTorques()`、`getJointVelocities()`、
`getNormalizedMomentum()`、`getBasePose()` 和 `getJointAngles()` 访问向量分块，
不要在上层代码中重复手写下标。

### 5.6 质心动量方程

质心动量与广义速度满足

$$
h=A(q)v,
$$

其中 $A(q)$ 是 centroidal momentum matrix。按浮动基速度 $v_b$ 和关节速度 $v_j$
分块：

$$
h=
\begin{bmatrix}
A_b(q) & A_j(q)
\end{bmatrix}
\begin{bmatrix}
v_b \\
v_j
\end{bmatrix}
=A_b(q)v_b+A_j(q)v_j.
$$

OCS2 状态给的是 $\bar{h}=h/m$，输入给的是 $v_j$，所以 mapping 反解浮动基速度：

$$
v_b=A_b(q)^{-1}\left[m\bar{h}-A_j(q)v_j\right].
$$

这就是为什么质心 mapping 不能只靠重新排列 $x,u$ 得到 $v$：它必须先知道当前
$A(q)$。`computeFloatingBaseCentroidalMomentumMatrixInverse()` 利用矩阵结构计算
$A_b$ 的逆，而不是把完整动量矩阵全部求逆。

### 5.7 状态微分

质心模型的系统流映射为

$$
\dot{x}=
\begin{bmatrix}
\dot{\bar{h}} \\
\dot{q}
\end{bmatrix}.
$$

对所有接触力 `f_i` 和 6-DoF 接触力矩 `tau_i`，归一化线动量变化率为

$$
\frac{d}{dt}\left(\frac{h_{\mathrm{linear}}}{m}\right)
=g+\frac{1}{m}\sum_i f_i.
$$

归一化角动量变化率为

$$
\frac{d}{dt}\left(\frac{h_{\mathrm{angular}}}{m}\right)
=\frac{1}{m}\sum_i
\left[(p_i-p_{\mathrm{com}})\times f_i+\tau_i\right].
$$

3-DoF 接触只贡献力；6-DoF 接触还贡献接触力矩。`q_dot` 部分由 mapping 得到的
Pinocchio 广义速度生成，其中 ZYX 欧拉角导数经过正确的角速度变换。

### 5.8 Full Centroidal 与 SRBD 的区别

`FullCentroidalDynamics`：

- 使用当前 $q$ 计算完整 $A(q)$；
- 考虑关节速度 $v_j$ 对总质心动量的贡献 $A_j(q)v_j$；
- 惯量和质量分布随当前构型变化；
- 更准确，但每次更新和求导的代价更高。

`SingleRigidBodyDynamics`（SRBD）：

- 使用 nominal configuration 得到的固定质心惯量；
- 使用名义 CoM 到 base 的偏移；
- 忽略内部关节运动对整体动量的直接贡献；
- 仍会做正运动学来获得接触 frame 位置；
- 更快，但大幅摆腿或构型变化时近似误差会增大。

不能把 SRBD 理解成“完全没有关节”。关节位置仍用于运动学，关节速度也仍作为
输入的一部分；被简化的是质量分布和内部运动对质心动量的影响。

### 5.9 数值动力学与 AD 动力学

- `PinocchioCentroidalDynamics` 使用 Pinocchio 的解析算法和导数；
- `PinocchioCentroidalDynamicsAD` 把 $f(x,u)$ 录制成 CppAD 模型，再从生成库计算
  函数值和 Jacobian；
- `updateCentroidalDynamics()` 更新当前构型的质心量；
- `updateCentroidalDynamicsDerivatives()` 更新解析线性化所需的导数缓存。

上层 `PreComputation` 若已经刷新这些数据，其他约束和运动学对象应复用同一份
`PinocchioInterface::Data`，避免重复计算。

### 5.10 与完整刚体状态互相转换

`CentroidalModelRbdConversions` 用于质心状态与完整刚体状态之间转换，并可调用
RNEA 计算广义力。

本包使用的 RBD state 排列为：

$$
x_{\mathrm{RBD}}=
\begin{bmatrix}
\theta_{\mathrm{base}}^{\mathrm{ZYX}} \\
p_{\mathrm{base}} \\
q_{\mathrm{joint}} \\
\omega_{\mathrm{base}}^{W} \\
v_{\mathrm{base}}^{W} \\
v_{\mathrm{joint}}
\end{bmatrix}.
$$

注意它和质心状态中的 base pose 顺序不同，也和部分 ROS 消息常见的“位置在前、
姿态在后”约定不同。跨接口时必须显式检查顺序。

RNEA 会把世界系接触 wrench 转换到对应 parent joint 坐标系后作为外力加入，输出
包含 6 维浮动基 wrench 和驱动关节力矩。实际控制通常只取驱动关节部分。

---

## 6. `ocs2_self_collision`：自碰撞距离与约束

### 6.1 从 URDF 到碰撞对

`PinocchioGeometryInterface` 从原始 URDF 中读取 collision geometry，构造
`pinocchio::GeometryModel`。碰撞对可按两种方式指定：

- 直接给 GeometryObject 的索引对；
- 给两个 link 名称。若一个 link 包含多个 collision object，会加入两个 link 之间
  所有几何体组合。

构造几何接口时不会自动把机器人所有几何体两两相配；只有显式添加的 pair 才会被
计算。这样能排除本来就相邻或允许接触的 link，降低优化开销。

Pinocchio 版本和系统配置不同，底层碰撞库可能是 COAL 或旧版 `hpp-fcl`。
`collision_compat.h` 为两者提供统一别名。

### 6.2 距离约束的含义

设第 $i$ 对几何体的有符号最小距离为 $d_i(q)$，允许的最小安全距离为
$d_{\min}$，则 `SelfCollision` 返回

$$
h_i(q)=d_i(q)-d_{\min}.
$$

作为 OCS2 不等式约束时，应满足

$$
h_i(q)\geq 0.
$$

例如 $d_{\min}=0.05\,\mathrm{m}$：

- 实际距离 $0.08\,\mathrm{m}$：$h=+0.03\,\mathrm{m}$，满足安全余量；
- 实际距离 $0.03\,\mathrm{m}$：$h=-0.02\,\mathrm{m}$，违反安全余量；
- 实际距离小于或等于 0：几何体接触或已经穿透。

这里的“violation”变量名容易误导：函数实际返回的是**约束余量**，正值安全，负值
才是违反约束。

### 6.3 解析距离 Jacobian

解析距离 Jacobian 要回答的问题是：当机器人广义坐标 $q$ 发生一个很小的变化
$\delta q$ 时，两个碰撞体之间的最短距离 $d$ 会变化多少：

$$
\delta d \approx \frac{\partial d}{\partial q}\delta q.
$$

对每个碰撞 pair，这一行计算最终得到一个 $1\times n_v$ 的行向量。它的第 $j$ 个
元素表示第 $j$ 个广义自由度发生微小运动时，两个碰撞体的距离在一阶近似下增大还是
减小。

#### 第一步：取得两个碰撞体的最近点

碰撞库首先返回两个世界系最近点 $p_1$、$p_2$ 和有符号最短距离 $d$：

```text
物体 1                        物体 2
┌────────┐                  ┌────────┐
│        │  p1 ●────────● p2│        │
└────────┘                  └────────┘
              最短连线
```

对应的约束余量是：

$$
h(q)=d(q)-d_{\min}.
$$

因为安全距离 $d_{\min}$ 是常数，所以：

$$
\frac{\partial h}{\partial q}
=\frac{\partial d}{\partial q}.
$$

#### 第二步：把 parent joint Jacobian 平移到最近点

Pinocchio 给出的是 parent joint 原点的 Jacobian，但是碰撞距离发生在几何体表面的
最近点处。设 joint 原点位置为 $p_J$，最近点位置为 $p$，二者的世界系偏移为：

$$
r=p-p_J.
$$

最近点的线速度包含 joint 原点的平移运动和 joint 旋转产生的附加运动：

$$
v_p=v_J+\omega_J\times r.
$$

即使 joint 原点的位置完全不变，只要 joint 发生旋转，远离 joint 原点的碰撞点也会
沿圆弧运动，因此不能只使用 joint Jacobian 的线速度部分。

当前代码使用的 joint Jacobian 排列是：

$$
J_J=
\begin{bmatrix}
J_{\mathrm{linear}} \\
J_{\mathrm{angular}}
\end{bmatrix},
$$

并满足：

$$
v_J=J_{\mathrm{linear}}\delta q,
\qquad
\omega_J=J_{\mathrm{angular}}\delta q.
$$

定义反对称矩阵 $[r]_{\times}$，使其满足：

$$
[r]_{\times}a=r\times a.
$$

由于旋转产生的速度是 $\omega\times r$，而不是 $r\times\omega$，所以：

$$
\omega\times r=-r\times\omega=-[r]_{\times}\omega.
$$

代入后得到最近点的位置 Jacobian：

$$
\boxed{
J_p=J_{\mathrm{linear}}
-[r]_{\times}J_{\mathrm{angular}}
}.
$$

这就是公式中负号的来源。代码对两个最近点分别执行相同计算：

```cpp
const vector3_t pt1Offset =
    distanceArray[i].nearest_points[0] - joint1Position;
const matrix_t pt1Jacobian =
    joint1Jacobian.topRows(3)
    - skewSymmetricMatrix(pt1Offset) * joint1Jacobian.bottomRows(3);
```

各矩阵的尺寸为：

```text
J_linear、J_angular : 3 × nv
[r]×                : 3 × 3
J_p                 : 3 × nv
```

这里使用 `LOCAL_WORLD_ALIGNED` Jacobian，所以速度和偏移 $r$ 都在世界坐标轴下表达，
可以直接进行上述矩阵运算。

#### 第三步：计算两个最近点的相对运动

两个最近点的位置差为：

$$
s=p_2-p_1.
$$

它们在 $\delta q$ 下的微小位移分别为：

$$
\delta p_1=J_{p_1}\delta q,
\qquad
\delta p_2=J_{p_2}\delta q.
$$

因此相对位置的变化为：

$$
\delta s
=\delta p_2-\delta p_1
=\left(J_{p_2}-J_{p_1}\right)\delta q.
$$

代码中的 `differenceJacobian` 就是：

```cpp
const matrix_t differenceJacobian = pt2Jacobian - pt1Jacobian;
```

#### 第四步：只保留沿最近点连线方向的运动

两点间距离和单位连线方向分别为：

$$
d=\lVert p_2-p_1\rVert=\lVert s\rVert,
\qquad
n=\frac{p_2-p_1}{\lVert p_2-p_1\rVert}.
$$

对距离求微分：

$$
\delta d
=\frac{s^{\mathsf{T}}}{\lVert s\rVert}\delta s
=n^{\mathsf{T}}\delta s.
$$

代入两个点的相对运动，即得到最终的距离 Jacobian：

$$
\boxed{
\frac{\partial d}{\partial q}
\approx n^{\mathsf{T}}
\left(J_{p_2}-J_{p_1}\right)
}.
$$

矩阵尺寸为：

```text
nᵀ                  : 1 × 3
J_p2 - J_p1         : 3 × nv
∂d/∂q               : 1 × nv
```

左乘 $n^{\mathsf{T}}$ 的作用，是只保留会让两个物体立即靠近或远离的运动分量。垂直于
连线方向的运动对距离也可能有影响，但它在当前工作点通常是二阶变化，不出现在一阶
Jacobian 中。

例如，令：

$$
p_1=
\begin{bmatrix}0\\0\\0\end{bmatrix},
\qquad
p_2=
\begin{bmatrix}0.2\\0\\0\end{bmatrix}.
$$

此时 $n=[1,0,0]^{\mathsf{T}}$。若 $p_2$ 沿 $x$ 方向移动 $0.01\,\mathrm{m}$，一阶
距离变化就是 $0.01\,\mathrm{m}$。若它沿 $y$ 方向移动 $0.01\,\mathrm{m}$，一阶
距离变化为 0；实际距离会从 $0.2$ 变为：

$$
\sqrt{0.2^2+0.01^2}\approx0.20025,
$$

这个差值属于二阶小量，因此没有出现在一阶 Jacobian 中。

#### 穿透时的方向和公式的适用边界

未碰撞时，代码使用从 $p_1$ 指向 $p_2$ 的单位向量。碰撞库用负距离表示穿透时，
代码会反转这个向量：

```cpp
const vector3_t distanceVector = distanceArray[i].min_distance > 0
    ? (distanceArray[i].nearest_points[1]
       - distanceArray[i].nearest_points[0]).normalized()
    : (distanceArray[i].nearest_points[0]
       - distanceArray[i].nearest_points[1]).normalized();
```

这样沿分离方向运动时，有符号距离会增大，即从负数逐渐趋近于零；继续深入碰撞时，
有符号距离会减小。

这里写近似号，是因为推导使用的是**当前这组最近点和当前碰撞特征**。当最近特征从
一个面切换到另一个面、从面切换到棱或顶点时，距离函数可能不光滑。以下位置的
Jacobian 尤其需要谨慎：

- 两组不同最近点具有相同距离；
- 最近点所在的面、棱或顶点发生切换；
- 两个最近点完全重合，导致单位方向向量无法归一化；
- 几何体发生深度穿透。

在光滑表面、最近点唯一且运动很小时，这个公式就是有效的局部一阶导数。优化器进入
新的工作点后，会重新计算最近点和新的 Jacobian。

#### 从 $\partial d/\partial q$ 转换到 OCS2 的 $\partial h/\partial x$

调用解析线性化前需要：

```cpp
pinocchio::forwardKinematics(model, data, q);
pinocchio::updateGlobalPlacements(model, data);
pinocchio::computeJointJacobians(model, data, q);
```

`SelfCollisionConstraint` 本身使用缓存，因此派生类必须通过
`getPinocchioInterface(preComputation)` 返回已经完成上述更新的接口。随后 mapping
通过链式法则把 Pinocchio 坐标中的导数转换到 OCS2 状态：

$$
\frac{\partial h}{\partial x}
=\frac{\partial h}{\partial q}\frac{\partial q}{\partial x}
+\frac{\partial h}{\partial v}\frac{\partial v}{\partial x}.
$$

自碰撞距离只依赖机器人位姿，不直接依赖速度，因此代码把 $\partial h/\partial v$
置为零，再调用 mapping：

```cpp
std::tie(constraint.f, dfdq) =
    selfCollision_.getLinearApproximation(pinocchioInterface);

dfdv.setZero(dfdq.rows(), dfdq.cols());

std::tie(constraint.dfdx, std::ignore) =
    mappingPtr_->getOcs2Jacobian(state, dfdq, dfdv);
```

完整的数据链为：

```text
OCS2 状态 x
  → mapping 得到 Pinocchio 广义位置 q
  → 正运动学得到两个碰撞体的世界位姿
  → 碰撞库得到最近点 p1、p2 和距离 d
  → 将 joint Jacobian 平移到最近点，得到 J_p1、J_p2
  → 相减得到两个点的相对运动 Jacobian
  → 沿最近点连线方向投影，得到 ∂d/∂q
  → mapping 应用链式法则，得到 ∂h/∂x
```

可以把核心记成两句话：$J_{p_2}-J_{p_1}$ 表示两个最近点的**相对运动**；左乘
$n^{\mathsf{T}}$ 表示只保留其中会改变两点距离的运动分量。

严格来说，Pinocchio 几何 Jacobian 的列数对应配置流形切空间维数 $n_v$，不一定
等于配置向量维数 $n_q$。本目录质心模型使用 Translation + SphericalZYX 根关节，
满足 $n_q=n_v$；若改成四元数 FreeFlyer，则不能直接假设二者相等。

### 6.4 CppAD 自碰撞线性化为什么分两步

碰撞库的最近点搜索包含分支和复杂几何算法，不适合直接全部录入 CppAD。代码采用
两阶段方法：

1. 用普通碰撞库在当前 $q$ 下求世界系最近点和距离正负号；
2. 把最近点转换到各自 link 的局部坐标系；
3. 在 CppAD 图中把这些局部点视为参数，随 $q$ 做正运动学；
4. 对两个世界系点间距离求导，并减去 `minimumDistance`。

每个碰撞结果传入 7 个参数：第一个最近点 3 维、第二个最近点 3 维、距离正负号
1 维。它得到的是当前接触特征附近的局部线性化，而不是对“全局最近点搜索过程”
本身求导。

---

## 7. `ocs2_sphere_approximation`：碰撞几何球体化

### 7.1 为什么用球近似

球与障碍物或球与球之间的距离计算简单、连续，梯度也容易获得。该包把 URDF 中
选定 link 的碰撞几何体覆盖为若干球，供环境避障、软约束或可视化使用。

当前实现支持：

- box；
- cylinder；
- sphere。

网格等其他几何类型会抛出“不支持的 primitive”异常。

### 7.2 `maxExcess` 和 `shrinkRatio`

`maxExcess` 表示近似球表面允许超出原几何体表面的最大距离。它控制精度和球数量：

- `maxExcess` 越小，近似越贴合，通常需要更多球；
- `maxExcess` 越大，球更少、计算更快，但近似更保守；
- 这是**外包络误差**，不是球心间距，也不是允许的碰撞距离。

圆柱底面可能需要沿半径方向递归铺设多圈球。`shrinkRatio` 把总误差预算的一部分
留给轴向截面近似，另一部分留给圆形底面近似；代码要求
$0<\mathrm{shrinkRatio}<1$。

算法参考源码注释所列论文：A. Voelz 与 K. Graichen，2018，使用带有有界误差的
自动球体近似计算碰撞距离和梯度。

### 7.3 各几何体如何生成球

对 sphere：保留一个同半径、同中心的球。

对 box：

1. 根据三个边长和 `maxExcess` 选择候选球半径；
2. 计算三个轴方向各需要多少个球；
3. 重新调整间距和半径以覆盖整个长方体；
4. 在规则三维网格上生成球心。

对 cylinder：

1. 先在“直径 × 长度”的矩形截面上决定球半径和轴向数量；
2. 若一个球无法覆盖圆形底面，则在底面上按圆环递归布置球心；
3. 将底面各球心沿圆柱轴复制，形成完整三维球集合。

### 7.4 从物体局部球心到世界系球心

`SphereApproximation` 保存球心相对 GeometryObject 中心的局部坐标 $c_{\mathrm{local}}$。
运动学更新后，GeometryObject 的世界位姿为 $(R_{WO},p_{WO})$，所以

$$
c_{\mathrm{world}}=p_{WO}+R_{WO}c_{\mathrm{local}}.
$$

`PinocchioSphereInterface::computeSphereCentersInWorldFrame()` 执行的就是这个变换。
调用前至少要对机器人 `Data` 执行 `forwardKinematics(q)`。

### 7.5 球心运动学和 Jacobian

`PinocchioSphereKinematics` 把每一个碰撞球当成一个“只关心位置的末端点”，实现：

- `getPosition()`；
- `getPositionLinearApproximation()`。

速度、姿态误差以及它们的线性化目前未实现，调用会直接抛出异常。球心位置
Jacobian仍使用 joint Jacobian 平移公式，并通过 mapping 变换成 `df/dx`。

数值版使用外部更新过的 `PinocchioInterface` 缓存；CppAD 版把
`sphereCenters(x)` 录制成生成模型，不依赖外部运动学缓存。

---

## 8. `ocs2_self_collision_visualization`：RViz 距离标记

`GeometryInterfaceVisualization` 是本目录中直接继承 `rclcpp::Node` 的类。调用
`publishDistances(q)` 后，它会：

1. 对内部 Pinocchio 接口执行 `forwardKinematics(q)`；
2. 计算所有已配置碰撞对的最近距离；
3. 在相对话题 `distance_markers` 发布 `visualization_msgs/MarkerArray`；
4. 缓存本次最小距离，供 `getLastMinDistance()` 和
   `isCollisionDetected(threshold)` 查询。

每个显示出来的碰撞对最多包含 5 个 Marker：

- 从最近点 1 指向最近点 2 的箭头；
- 两个最近点的小球；
- 两端 GeometryObject 索引文字；
- 距离数值文字。

`activationDistance > 0` 时，仅显示距离小于该阈值的 pair，并按距离从绿色、黄色
渐变到红色；大于阈值的旧 Marker 会用 `DELETE` 消除。阈值小于等于 0 时显示所有
pair，颜色默认为绿色。

RViz 中添加 `MarkerArray`，订阅实际解析后的话题名即可。Marker 的 `frame_id` 必须
和 TF 树中的世界 frame 一致，否则数据虽然发布成功，RViz 仍可能显示不出来。

---

## 9. 一次 MPC 评估中的典型数据流

下面以质心模型、末端约束和自碰撞约束共同工作为例：

```text
优化器给出采样点 (t, x, u)
        │
        ├── mapping.getPinocchioJointPosition(x) ──► q
        ├── updateCentroidalDynamics(interface, info, q)
        ├── mapping.getPinocchioJointVelocity(x,u) ──► v
        │
        ├── forwardKinematics / frame placements / Jacobians
        │        └── 结果写入同一个 Pinocchio Data
        │
        ├── centroidal dynamics 读取 A(q)、frame 位置和接触 wrench
        ├── end-effector kinematics 读取 frame 位姿/Jacobian
        └── self-collision 读取 joint 位姿/Jacobian并计算几何距离
                 │
                 ▼
       返回 f、约束值、dfdx、dfdu 给 SQP/DDP
```

这里最关键的是：**更新函数和读取函数必须针对同一个 `PinocchioInterface` 副本、
同一个 $q$，并且更新请求必须覆盖所有下游消费者。**

---

## 10. 解析导数与 CppAD 应如何选择

解析/缓存版本适合：

- Pinocchio 已提供可靠的解析 Jacobian；
- 同一 $(x,u)$ 上有多个代价和约束，可通过 `PreComputation` 复用缓存；
- 对实时性能和内存分配较敏感。

CppAD/代码生成版本适合：

- 状态转换链较复杂，手推链式法则容易出错；
- 希望函数值和一阶导数由同一计算图自动保持一致；
- 可以接受初始化阶段生成/编译动态库的成本。

两种版本都不能弥补错误的状态语义。若 joint 顺序、Euler 角约定、接触顺序或坐标系
错了，自动微分只会精确地给出“错误模型”的导数。

调试导数时建议在随机但合理的状态附近对比：

```text
解析 Jacobian / CppAD Jacobian  vs  中心有限差分
```

靠近欧拉角奇异位形、碰撞最近特征切换或几何穿透点时，有限差分结果本身也可能不
稳定，应先换到光滑工作点再判断实现是否有误。

---

## 11. 常见错误与排查顺序

### 11.1 位置一直不变或落后一个周期

检查查询前是否对**同一份 Data** 调用了 `forwardKinematics()`；frame 位置还需
`updateFramePlacements()`。不要更新接口 A，却把接口 B 传给 kinematics。

### 11.2 函数值正确但 Jacobian 全零或明显错误

检查是否调用了 `computeJointJacobians()` 或
`computeForwardKinematicsDerivatives()`，以及 mapping 是否通过
`setPinocchioInterface()` 得到了当前缓存。

### 11.3 `q` 尺寸正确但机器人姿态畸形

尺寸正确不代表语义正确。逐项核对：

- 根关节是固定基、FreeFlyer，还是 Translation + SphericalZYX；
- base position/orientation 的先后顺序；
- Euler 角顺序；
- 关节名称和关节顺序；
- OCS2 状态到 Pinocchio `q` 的映射。

### 11.4 质心模型中把前 6 维当作 base twist

前 6 维是 $h/m$。base twist 必须通过当前 $A(q)$ 和输入中的关节速度反解，不能
直接复制。

### 11.5 接触力作用在错误的脚上

检查 `endEffectorFrameIndices` 的顺序和输入分块是否一致：所有 3-DoF 接触在前，
所有 6-DoF 接触在后。机器人自己的 LF/RF/LH/RH 约定也必须在边界处显式转换。

### 11.6 构造碰撞或球模型时提示没有原始 URDF

应通过 `getPinocchioInterfaceFromUrdfFile()` 或
`getPinocchioInterfaceFromUrdfString()` 创建接口，使其保存原始 XML。仅从解析后的
model tree 构造可能无法再次生成 GeometryModel。

### 11.7 自碰撞约束越优化越近

先确认约束方向：本包输出 $d-d_{\min}$，可行侧是大于等于 0。
还要确认上层把它注册为正确的不等式类型，而不是又取了一次负号。

### 11.8 碰撞 pair 数量不符合预期

一个 link 可能包含多个 `<collision>` 标签。按 link 名添加 pair 会展开成所有
GeometryObject 组合。打印 `GeometryModel::geometryObjects` 和 `collisionPairs`，
不要把 link 数量直接当成碰撞体数量。

### 11.9 修改模型后 CppAD 结果仍像旧模型

更换唯一 `modelName` 或设置 `recompileLibraries=true`，必要时清理对应的
`modelFolder` 子项。旧生成库与新的维数、frame 列表或 URDF 不匹配时不能复用。

### 11.10 多线程偶发错误

`Model` 可以只读共享，`Data` 是可变缓存。每个并行求值线程应持有自己的
`PinocchioInterface`/`Data`，不要让多个线程同时写同一份 Data。

---

## 12. 推荐源码阅读顺序

初次阅读建议按下面顺序，不要直接从碰撞或 AD 代码开始：

1. `ocs2_pinocchio_interface/PinocchioInterface.h`：理解 Model/Data 所有权；
2. `ocs2_pinocchio_interface/urdf.h`：理解模型怎样建立；
3. `ocs2_pinocchio_interface/PinocchioStateInputMapping.h`：理解 OCS2 与 Pinocchio
   的语义边界；
4. `PinocchioEndEffectorKinematics.cpp`：理解缓存、frame 和 Jacobian；
5. `ocs2_centroidal_model/AccessHelperFunctions.h`：记住状态和输入布局；
6. `CentroidalModelPinocchioMapping.cpp`：理解 $h=A(q)v$ 的反解；
7. `ModelHelperFunctions.cpp` 与 `PinocchioCentroidalDynamics.cpp`：理解系统方程；
8. `PinocchioGeometryInterface.cpp` 与 `SelfCollision.cpp`：理解距离及导数；
9. `SphereApproximation.cpp`：理解有界误差球近似；
10. 最后阅读各 `CppAd` 文件，观察普通函数如何被录制和生成代码。

---

## 13. 构建与测试

在工作空间根目录执行：

```bash
cd /home/ganhe/project/ocs2_ros2_ws

colcon build --symlink-install --packages-up-to \
  ocs2_pinocchio_interface \
  ocs2_centroidal_model \
  ocs2_self_collision \
  ocs2_sphere_approximation \
  ocs2_self_collision_visualization
```

构建后加载环境：

```bash
source install/setup.bash
```

运行相关测试：

```bash
colcon test --packages-select \
  ocs2_pinocchio_interface \
  ocs2_centroidal_model \
  ocs2_self_collision \
  ocs2_sphere_approximation

colcon test-result --verbose
```

若 CMake 在 Pinocchio 碰撞后端处报错，应同时检查 Pinocchio 版本、COAL/hpp-fcl
版本以及它们实际链接的库。该仓库的 CMake 已包含兼容处理，并会避免 Pinocchio
碰撞接口间接带入不一致的 Octomap ABI；不要在不了解依赖链时手工混用系统版和
其他前缀中的碰撞库。

---

## 14. 总结

这组功能包的核心可以压缩成四句话：

1. URDF 建立只读 `Model`，每个计算实例拥有自己的可变 `Data`；
2. mapping 明确定义 `OCS2 x,u` 与 `Pinocchio q,v` 的转换及导数链；
3. 运动学、质心动力学和碰撞查询都依赖调用者先正确更新 Data；
4. 数值解析版重用缓存，CppAD 版重用生成的计算图和动态库。

排查问题时，优先沿着下面的边界逐层确认，而不是先调优化器权重：

```text
URDF/根关节
  → q,v 的尺寸与顺序
  → 坐标系和 Euler 角约定
  → Data 更新是否完整
  → 函数值是否正确
  → Jacobian 是否正确
  → OCS2 约束方向和求解器配置
```
