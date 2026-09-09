# ocs2_switched_model_msgs

四足 switched-model 在 ROS 2 上的**消息和服务定义**。本包不求解 MPC，也不发布话题，只生成接口类型。

C++ 侧的互转在 `ocs2_switched_model_interface/ros_msg_conversions`。

```
键盘 / 离线 CSV
        │
        ▼
ocs2_anymal_commands          组消息并发布 / 调服务
        │
        ├─ ScheduledGaitSequence  →  <robot>_mpc_gait_schedule
        ├─ MpcTargetTrajectories  →  <robot>_mpc_target          （Dummy）
        └─ TrajectoryRequest      →  <controller>/trajectory_request
        │
        ▼
GaitReceiver / 控制器         写入 GaitSchedule，开始跟踪
```

---

## 新手需要先记住

### 接触模式是 0–15 的整数

`mode = LF*8 + RF*4 + LH*2 + RH*1`

| 名字 | 数值 | 含义 |
| --- | --- | --- |
| `FLY` | 0 | 四脚腾空 |
| `LF_RH` | 9 | 对角小跑的一组支撑 |
| `RF_LH` | 6 | 对角小跑的另一组支撑 |
| `STANCE` | 15 | 四足全着地 |

### `Gait` 用相位，不用绝对时刻

- `duration`：一个周期多少秒
- `mode_sequence`：本周期内依次出现的接触模式
- `event_phases`：切换点，取值 **(0, 1)**，**比 `mode_sequence` 少一个**（不含周期的 0 和 1）

键盘选步态走的是 `ocs2_msgs/ModeSchedule`（绝对切换时刻），不是本包的 `Gait`。离线动作 CSV 解码成 `Gait` 再装进下面两种消息。

---

## 三种类型分别给谁用

| 类型 | 有没有绝对时间 | 谁发 | 谁收 |
| --- | --- | --- | --- |
| `Gait` / `GaitSequence` | 无 | 嵌在下面两种里 | — |
| `ScheduledGaitSequence` | 有 `start_time` | `MotionCommandDummy` | `GaitReceiver` |
| `TrajectoryRequest` | 无（控制器自己插） | `MotionCommandController` | 实机控制器服务端 |

Dummy 仿真要把参考轨迹和步态对齐：两条话题共用同一个 `start_time`（通常是 `observation.time + 1s`）。实机没有 observation 时间基准，所以改用服务把轨迹和步态一次送出。
