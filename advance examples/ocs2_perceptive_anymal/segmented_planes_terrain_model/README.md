# segmented_planes_terrain_model

`TerrainModel` 的**感知实现**：把凸平面分割结果变成 MPC 能查询的

- 局部切平面（落足点附近的地面姿态）
- 凸落足域（平面块内长出来的凸多边形）
- 有符号距离场 SDF（碰撞回避）

本包链接 `legged_switched_model`（ComKino 内核 fork），不要再和原版
`ocs2_switched_model_interface` 链进同一个进程。

普通 `ocs2_anymal_mpc` 默认用一块水平面。感知 demo 以及
`legged_comkino_interface` 的 TerrainReceiver 改用本包，才能看见台阶和缝隙。

本包是库，没有独立节点。

```
凸平面分割节点
        │  /convex_plane_decomposition_ros/planar_terrain
        ▼
SegmentedPlanesTerrainModelRos     ← 本包，ROS 线程里建模型
        │  getTerrainModel() 拿走所有权
        ▼
TerrainReceiver (MPC 求解前)       ← ocs2_quadruped_interface
        │
        ▼
摆动规划 / 落足约束 / CollisionAvoidanceCost
```

离线 demo（`PerceptiveMpcDemo`）不订阅话题，直接用图像跑分割再构造 `SegmentedPlanesTerrainModel`。

---

## 查询约定

查询点在**世界系**，沿**重力**（世界 -z）投到平面上，不是沿平面法向。

`TerrainPlane` 存的是 world→terrain，法向是地形系 z 轴。
`ConvexTerrain.boundary` 在地形系 x-y，原点是本次投影点。

SDF 不会在构造时自动生成，要再调 `createSignedDistanceBetween()`。没有 SDF 时碰撞代价拿不到距离场。

---

## 源文件

| 文件 | 作用 |
| --- | --- |
| `SegmentedPlanesTerrainModel` | 实现 `TerrainModel` 查询 |
| `SegmentedPlanesTerrainModelRos` | 订阅分割话题、建 SDF、发可视化点云 |
| `SegmentedPlanesSignedDistanceField` | `grid_map` SDF 的薄封装 |
| `SegmentedPlanesTerrainVisualization` | 凸落足域 → RViz Marker |

---

## 话题（ROS 包装）

| 方向 | 话题 | 内容 |
| --- | --- | --- |
| 订阅 | `/convex_plane_decomposition_ros/planar_terrain` | 分割后的平面块 + 高程图 |
| 发布 | `/convex_plane_decomposition_ros/signed_distance_field` | 贴着表面的 SDF 点云，只给 RViz |
