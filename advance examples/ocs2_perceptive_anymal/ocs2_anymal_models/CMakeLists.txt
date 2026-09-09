cmake_minimum_required(VERSION 3.14)
project(ocs2_anymal_models)

# -----------------------------------------------------------------------------
# ANYmal 刚体模型层：URDF → Pinocchio 运动学 / 质心惯量 / 解析 IK。
#
# 产物：
#   库  ocs2_anymal_models
#   无 MPC 节点。visualize.launch.py 只开 RViz 看 URDF。
# 依赖：
#   ocs2_switched_model_interface  状态约定、Kinematics/Com 基类
#   ocs2_pinocchio_interface       URDF → Pinocchio
# configure_file 会把源码路径写进 include/.../package_path.h，测试用它找 URDF。
# -----------------------------------------------------------------------------

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(ocs2_switched_model_interface REQUIRED)
find_package(ocs2_pinocchio_interface REQUIRED)

# 运行时把源码根路径写进 package_path.h，测试和 getUrdfPath() 用它找 URDF。
configure_file(
        "${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/package_path.h.in"
        "${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/package_path.h" @ONLY
)

# 核心库：frame 声明、关节重排、正运动学、COM、解析 IK。
add_library(${PROJECT_NAME}
        src/AnymalModels.cpp
        src/FrameDeclaration.cpp
        src/QuadrupedPinocchioMapping.cpp
        src/QuadrupedInverseKinematics.cpp
        src/QuadrupedKinematics.cpp
        src/QuadrupedCom.cpp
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
        ${ocs2_switched_model_interface_TARGETS}
        ${ocs2_pinocchio_interface_TARGETS}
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

# visualize.launch.py、RViz 配置、URDF 和 frame_declaration 装到 share。
install(
        DIRECTORY config launch urdf
        DESTINATION share/${PROJECT_NAME}/
)

ament_export_dependencies(ocs2_switched_model_interface ocs2_pinocchio_interface)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
    find_package(ament_cmake_gtest)

    # 对称惯量求解（不依赖 URDF）。
    ament_add_gtest(${PROJECT_NAME}_switched_model_test test/TestDynamicsHelpers.cpp)
    target_link_libraries(${PROJECT_NAME}_switched_model_test ${PROJECT_NAME})

    # Pinocchio 实现 vs RobCoGen 对照，以及 frame / IK 单元测试。
    # 不要把 test/camel/generated/ 加进来。
    ament_add_gtest(TestQuadrupedPinocchio
            test/camel/AnymalCamelCom.cpp
            test/camel/AnymalCamelKinematics.cpp
            test/TestFrameDeclaration.cpp
            test/TestInverseKinematics.cpp
            test/TestQuadrupedPinocchioCom.cpp
            test/TestQuadrupedPinocchioKinematics.cpp
    )
    target_link_libraries(TestQuadrupedPinocchio ${PROJECT_NAME})
endif()

ament_package()
