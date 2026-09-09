# 若干个 Gait 按时间首尾相接。
#
# 对应 C++ 的 GaitSchedule::GaitSequence。MPC 会按数组顺序依次执行：
# 前一个 gait 的 duration 走完，立刻开始下一个。
#
# 这里没有绝对开始时间。需要“从 MPC 时刻 t 起执行整段序列”时，
# 用 ScheduledGaitSequence；需要连同参考轨迹一起交给控制器时，
# 用 TrajectoryRequest 服务。
#
# Sequence of gaits

Gait[] gaits
