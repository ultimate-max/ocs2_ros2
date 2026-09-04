cmake_minimum_required(VERSION 3.14)
project(ocs2_mpcnet_core)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT DEFINED PYTHON_INSTALL_DIR)
    set(PYTHON_INSTALL_DIR "${CMAKE_INSTALL_PREFIX}/lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages")
endif()

find_package(ament_cmake REQUIRED)
find_package(Python COMPONENTS Interpreter Development)
find_package(pybind11 CONFIG)
find_package(ocs2_python_interface REQUIRED)
find_package(ocs2_ros_interfaces REQUIRED)

# Official onnxruntimeConfig.cmake is not on the default search path unless the
# library was installed to /usr/local. Fall back to a workspace-local prefix.
if(NOT onnxruntime_DIR)
    get_filename_component(_ocs2_ws_root "${CMAKE_INSTALL_PREFIX}/../.." ABSOLUTE)
    set(_ort_dir "${_ocs2_ws_root}/thirdparty/onnxruntime/share/cmake/onnxruntime")
    if(EXISTS "${_ort_dir}/onnxruntimeConfig.cmake")
        set(onnxruntime_DIR "${_ort_dir}")
    endif()
endif()
find_package(onnxruntime REQUIRED)

# Config package exports onnxruntime::onnxruntime; this package includes headers
# as <onnxruntime/...> and links the un-namespaced target name.
if(TARGET onnxruntime::onnxruntime)
    get_target_property(_ORT_INC onnxruntime::onnxruntime INTERFACE_INCLUDE_DIRECTORIES)
    if(_ORT_INC)
        get_filename_component(_ORT_INC_PARENT "${_ORT_INC}" DIRECTORY)
        set(onnxruntime_INCLUDE_DIRS "${_ORT_INC_PARENT}" "${_ORT_INC}")
    endif()
    if(NOT TARGET onnxruntime)
        add_library(onnxruntime ALIAS onnxruntime::onnxruntime)
    endif()
    get_filename_component(_ORT_PREFIX "${onnxruntime_DIR}/../../.." ABSOLUTE)
    set(_ORT_CONFIG_DIR "${onnxruntime_DIR}")
endif()

add_library(${PROJECT_NAME}
        src/control/MpcnetBehavioralController.cpp
        src/control/MpcnetOnnxController.cpp
        src/dummy/MpcnetDummyLoopRos.cpp
        src/dummy/MpcnetDummyObserverRos.cpp
        src/rollout/MpcnetDataGeneration.cpp
        src/rollout/MpcnetPolicyEvaluation.cpp
        src/rollout/MpcnetRolloutBase.cpp
        src/rollout/MpcnetRolloutManager.cpp
        src/MpcnetInterfaceBase.cpp
)

target_include_directories(${PROJECT_NAME}
        PUBLIC
        ${onnxruntime_INCLUDE_DIRS}
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PUBLIC ${OCS2_CXX_FLAGS})
target_compile_definitions(${PROJECT_NAME} PUBLIC ${OCS2_CXX_DEFINITIONS})

target_link_libraries(${PROJECT_NAME} PUBLIC
        ${ocs2_python_interface_TARGETS}
        ${ocs2_ros_interfaces_TARGETS}
        onnxruntime
)

if(DEFINED _ORT_PREFIX)
    set_target_properties(${PROJECT_NAME} PROPERTIES
            BUILD_RPATH "${_ORT_PREFIX}/lib64"
            INSTALL_RPATH "${_ORT_PREFIX}/lib64"
    )
endif()

pybind11_add_module(MpcnetPybindings SHARED src/MpcnetPybindings.cpp)
target_link_libraries(MpcnetPybindings PRIVATE ${PROJECT_NAME})

install(
        DIRECTORY include/
        DESTINATION include/${PROJECT_NAME}
)

install(
        TARGETS ${PROJECT_NAME}
        EXPORT export_${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

install(TARGETS MpcnetPybindings
        DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}"
)

ament_export_dependencies(ocs2_python_interface ocs2_ros_interfaces onnxruntime)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_python_install_package(${PROJECT_NAME})

if(DEFINED _ORT_CONFIG_DIR)
    configure_file(
            "${CMAKE_CURRENT_SOURCE_DIR}/cmake/onnxruntime_hint.cmake.in"
            "${CMAKE_CURRENT_BINARY_DIR}/onnxruntime_hint.cmake"
            @ONLY
    )
    ament_package(CONFIG_EXTRAS "${CMAKE_CURRENT_BINARY_DIR}/onnxruntime_hint.cmake")
else()
    ament_package()
endif()
