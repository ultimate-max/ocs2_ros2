cmake_minimum_required(VERSION 3.14)
project(ocs2_anymal_loopshaping_mpc)

# -----------------------------------------------------------------------------
# 感知 / loopshaping MPC：滤波器增广 + 可选地形 demo。
#
# 产物：
#   库  ocs2_anymal_loopshaping_mpc
#   节点 mpc_node / dummy_mrt_node / perceptive_demo
# 依赖：
#   ocs2_anymal_mpc                         普通 getAnymalInterface
#   ocs2_quadruped_loopshaping_interface    48 维增广 OCP
# perceptive_demo 从本包 share 读 data/*.png（含 stairs.png）和 config/。
# -----------------------------------------------------------------------------

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(ocs2_anymal_mpc REQUIRED)
find_package(ocs2_quadruped_loopshaping_interface REQUIRED)
find_package(ament_index_cpp REQUIRED)

# 把普通 QuadrupedInterface 包成 loopshaping 接口。
add_library(${PROJECT_NAME}
        src/AnymalLoopshapingInterface.cpp
)

target_include_directories(${PROJECT_NAME}
        PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PUBLIC ${OCS2_PINOCCHIO_FLAGS})
target_compile_definitions(${PROJECT_NAME} PUBLIC ${OCS2_CXX_DEFINITIONS})

target_link_libraries(${PROJECT_NAME} PUBLIC
        ${ocs2_anymal_mpc_TARGETS}
        ${ocs2_quadruped_loopshaping_interface_TARGETS}
)

# 交互式求解。argv[1]=URDF 路径，argv[2]=配置名。
add_executable(${PROJECT_NAME}_mpc_node src/AnymalLoopshapingMpcNode.cpp)
target_link_libraries(${PROJECT_NAME}_mpc_node ${PROJECT_NAME})

# loopshaping dummy 仿真（48 维观测）。
add_executable(${PROJECT_NAME}_dummy_mrt_node src/AnymalLoopshapingDummyMrt.cpp)
target_link_libraries(${PROJECT_NAME}_dummy_mrt_node ${PROJECT_NAME})

# 过障闭环：PNG → 平面分割 → MPC-MRT。不走上面两个节点。
add_executable(${PROJECT_NAME}_perceptive_demo src/PerceptiveMpcDemo.cpp)
target_link_libraries(${PROJECT_NAME}_perceptive_demo
        ${PROJECT_NAME}
        ament_index_cpp::ament_index_cpp
)

install(
        TARGETS ${PROJECT_NAME}
        EXPORT export_${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

install(
        DIRECTORY include/
        DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
        ${PROJECT_NAME}_mpc_node
        ${PROJECT_NAME}_dummy_mrt_node
        ${PROJECT_NAME}_perceptive_demo
        DESTINATION lib/${PROJECT_NAME}
)

# task.info / loopshaping.info / launch / 楼梯 PNG 都装到 share，demo 用 ament_index 找。
install(
        DIRECTORY config launch data
        DESTINATION share/${PROJECT_NAME}/
)

ament_export_dependencies(ocs2_anymal_mpc ocs2_quadruped_loopshaping_interface)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
    find_package(ament_cmake_gtest)

    # 增广 OCP 基准、原地 trot / demo_motion 跟踪、权重灵敏度。
    ament_add_gtest(${PROJECT_NAME}_test
            test/testProblemFormulation.cpp
            test/testMotionTracking.cpp
            test/testSensitivity.cpp
    )
    target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})
endif()

ament_package()
