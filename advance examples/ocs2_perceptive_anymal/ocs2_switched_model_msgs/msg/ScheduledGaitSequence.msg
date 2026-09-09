# 带绝对开始时间的步态序列。
#
# Dummy 动作回放（MotionCommandDummy）把它发到
#   <robotName>_mpc_gait_schedule
# GaitReceiver 在下一轮 MPC 求解前写入 GaitSchedule：
#   setGaitSequenceAtTime(gaits, start_time)
#
# start_time 是 MPC 内部时间轴上的秒，不是 ROS 时钟。
# 必须和同时发布的 TargetTrajectories 对齐，否则接触切换会相对参考轨迹错位。
# 命令层通常取 observation.time + 1s，给通信和本轮求解留余量。
#
# 为什么不把轨迹也塞进这条消息：Dummy 路径上轨迹走 ocs2_msgs/MpcTargetTrajectories，
# 步态走本消息，两条话题共用同一个 start_time。实机控制器则改用 TrajectoryRequest
# 把两者捆成一次服务调用。
#
# Scheduled list of gaits

float32 start_time                 # 序列开始的绝对 MPC 时间（秒）
GaitSequence gait_sequence
