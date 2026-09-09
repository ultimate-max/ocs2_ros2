cmake_minimum_required(VERSION 3.14)
project(ocs2_switched_model_msgs)

# -----------------------------------------------------------------------------
# 四足 switched-model 在 ROS 2 上的消息 / 服务定义。
#
# 本包没有 C++ 源码。rosidl 根据下面的 .msg / .srv 生成接口。
# 命令层（ocs2_anymal_commands）发布这些类型；
# GaitReceiver 订阅 ScheduledGaitSequence，控制器实现 TrajectoryRequest。
#
# 依赖 ocs2_msgs：TrajectoryRequest 里嵌了 MpcTargetTrajectories。
# -----------------------------------------------------------------------------

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ocs2_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/Gait.msg"
        "msg/GaitSequence.msg"
        "msg/ScheduledGaitSequence.msg"
        "srv/TrajectoryRequest.srv"
        DEPENDENCIES std_msgs ocs2_msgs
)

ament_package()
