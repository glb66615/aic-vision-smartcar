cmake_minimum_required(VERSION 3.8)
project(track_robot)

# colcon 默认 CMAKE_BUILD_TYPE 为空 = 一个 -O 都没有。本工程有大量手写像素循环
# （逆透视查表、道路掩码、逐行游程、连通域），-O0 下慢 7 倍：实测 Zero 2W 上
# ipm 20.3 → 2.96 ms/帧、det 18.2 → 8.0、单帧 43.3 → 15.0 ms、cpu1 100% → 45%，
# fps 22 → 30。所以这里兜底：没人指定构建类型时一律 Release。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "构建类型" FORCE)
  message(STATUS "CMAKE_BUILD_TYPE 未指定 -> Release（-O3 -DNDEBUG）")
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)

# ncnn（数字分类 CNN 用）：板端是从源码编的静态库，装在 ~/ncnn-install
# 只用静态库 + OpenMP，不需要 Vulkan（Zero 2W 没有 GPU）
set(NCNN_ROOT "$ENV{HOME}/ncnn-install")
find_path(NCNN_INCLUDE_DIR ncnn/net.h PATHS ${NCNN_ROOT}/include NO_DEFAULT_PATH)
find_library(NCNN_LIB NAMES ncnn PATHS ${NCNN_ROOT}/lib NO_DEFAULT_PATH)
if(NOT NCNN_INCLUDE_DIR OR NOT NCNN_LIB)
  message(FATAL_ERROR "找不到 ncnn：期望 ${NCNN_ROOT}/include/ncnn/net.h 与 ${NCNN_ROOT}/lib/libncnn.a")
endif()
message(STATUS "ncnn: ${NCNN_LIB}")
find_package(OpenMP REQUIRED)

# 8081 叠加/日志与 /state 快照各自一个 TU：改了画图不用重编整个主循环
set(TRACK_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../src)
add_executable(capture_cv
  ${TRACK_SRC_DIR}/capture_cv.cpp
  ${TRACK_SRC_DIR}/platform/overlay.cpp
  ${TRACK_SRC_DIR}/platform/snapshot.cpp)
target_compile_features(capture_cv PUBLIC cxx_std_17)
target_compile_definitions(capture_cv PRIVATE TRACK_ROBOT_WITH_ROS)
target_include_directories(capture_cv PRIVATE
  ${TRACK_SRC_DIR}
  include
  ${NCNN_INCLUDE_DIR}
  ${NCNN_ROOT}/include/ncnn
  ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(capture_cv rclcpp std_msgs)
target_link_libraries(capture_cv ${OpenCV_LIBRARIES} ${NCNN_LIB} OpenMP::OpenMP_CXX pthread)

add_executable(dataset_capture_node src/dataset_capture_node.cpp)
target_compile_features(dataset_capture_node PUBLIC cxx_std_17)
target_include_directories(dataset_capture_node PRIVATE ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(dataset_capture_node rclcpp)
target_link_libraries(dataset_capture_node ${OpenCV_LIBRARIES})

add_executable(serial_bridge_node src/serial_bridge_node.cpp)
target_compile_features(serial_bridge_node PUBLIC cxx_std_17)
target_include_directories(serial_bridge_node PRIVATE include)
ament_target_dependencies(serial_bridge_node rclcpp std_msgs)
target_link_libraries(serial_bridge_node pthread)

install(TARGETS
  capture_cv
  dataset_capture_node
  serial_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES systemd/track-robot.service
  DESTINATION share/${PROJECT_NAME}/systemd
)

# 纯逻辑单元测试（状态机/消息总线/融合/串口帧解析），不依赖 OpenCV/ROS/V4L2：
#   colcon build --cmake-args -DTRACK_ROBOT_BUILD_TESTS=ON
# 也可直接运行 tests/run_tests.sh
option(TRACK_ROBOT_BUILD_TESTS "构建纯逻辑单元测试" OFF)
if(TRACK_ROBOT_BUILD_TESTS)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_core.cpp)
    add_executable(test_core ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_core.cpp)
    target_compile_features(test_core PRIVATE cxx_std_17)
    target_include_directories(test_core PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../src
      include)
  endif()
  # 拐点检测（纯头文件，modules/corner_detect.hpp）：本机/板端都能直接编译运行
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_corner_detect.cpp)
    add_executable(test_corner_detect
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_corner_detect.cpp)
    target_compile_features(test_corner_detect PRIVATE cxx_std_17)
    target_include_directories(test_corner_detect PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../src)
  endif()
  # 数字大小决策 + 标签配对（纯头文件，modules/digit_target.hpp）
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_digit_target.cpp)
    add_executable(test_digit_target
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_digit_target.cpp)
    target_compile_features(test_digit_target PRIVATE cxx_std_17)
    target_include_directories(test_digit_target PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../src)
  endif()
  # 环岛/岔道地图状态机（纯头文件，modules/roundabout.hpp）
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_roundabout.cpp)
    add_executable(test_roundabout
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_roundabout.cpp)
    target_compile_features(test_roundabout PRIVATE cxx_std_17)
    target_include_directories(test_roundabout PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../src)
  endif()
  # ---- 下面这些以前根本不在 CMake 里（或 include 了不存在的 *_stageB*.hpp），
  # ---- 所以长期没跑过：现在一并挂上，`-DTRACK_ROBOT_BUILD_TESTS=ON` 才是真的全绿才算过。
  # 纯头文件测试：pick_ramp / red_avoid / ring2_gate / start_odometer / red_edges / turn_class
  foreach(_t pick_ramp red_avoid ring2_gate start_odometer red_edges turn_class)
    if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_${_t}.cpp)
      add_executable(test_${_t}
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_${_t}.cpp)
      target_compile_features(test_${_t} PRIVATE cxx_std_17)
      target_include_directories(test_${_t} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../src)
    endif()
  endforeach()
  # 单侧布线的几何（vision/road_runs.hpp）要 OpenCV 头，链接只用到 core
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_center_from_sides.cpp)
    add_executable(test_center_from_sides
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_center_from_sides.cpp)
    target_compile_features(test_center_from_sides PRIVATE cxx_std_17)
    target_include_directories(test_center_from_sides PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../src
      ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(test_center_from_sides ${OpenCV_LIBS})
  endif()
endif()

ament_package()
