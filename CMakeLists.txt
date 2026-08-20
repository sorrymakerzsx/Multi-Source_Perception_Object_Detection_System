# ROS2 ament_cmake 构建入口：生成自定义消息、编译唯一可执行文件并安装模型/运行库。
cmake_minimum_required(VERSION 3.8)
project(ros_rknn)

# 使用 C++17（ROS2 Humble 默认）。
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# ament_cmake：ROS2 CMake 包框架；rclcpp：C++ Node/Topic/Executor API；
# sensor_msgs/std_msgs：标准消息；rosidl_default_generators：从 msg 文件生成 C++ 类型。
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# ---- 自定义消息 ----
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BoundingBox.msg"
  "msg/YoloResult.msg"
  "msg/Frame.msg"
  DEPENDENCIES std_msgs
)
# 生成结果会提供 ros_rknn/msg/*.hpp；DEPENDENCIES 表示 YoloResult 使用了 std_msgs/Header。

# ---- 硬件三方库（rknn / rga，已随包拷贝到 third_party/）----
set(RKNN_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/rknn/include)
set(RGA_INCLUDE_DIR  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/rga/include)
set(RKNN_LIB ${CMAKE_CURRENT_SOURCE_DIR}/third_party/rknn/lib/librknnrt.so)
set(RGA_LIB  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/rga/lib/librga.so)

include_directories(
  include
  ${RKNN_INCLUDE_DIR}
  ${RGA_INCLUDE_DIR}
)
# third_party 中的头和库来自 RK3588 SDK，仅能链接到匹配架构/Runtime 的板端程序。

# libdrm（DRM 显示）—— 用 pkg-config 解析 include/lib 路径，
# 避免硬编码 /usr/include/libdrm 等（drm_fourcc.h 等头在不同发行版位置不同）。
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBDRM REQUIRED libdrm)
include_directories(${LIBDRM_INCLUDE_DIRS})

# ---- 可执行文件 ----
add_executable(ros_rknn_node
  src/main.cpp
  src/v4l2_capture.cpp
  src/drm_display.cpp
  src/rga_resize.cpp
  src/rknn_yolo.cpp
  src/imu_sh3001.cpp
  src/overlay.cpp
  src/imu_node.cpp
  src/yolo_node.cpp
  src/camera_display_node.cpp
)
# 三个 ROS2 Node 被链接进同一个可执行文件，这是 Frame.msg 中 dma_fd 可直接使用的前提。

target_link_libraries(ros_rknn_node
  ${RKNN_LIB}
  ${RGA_LIB}
  ${LIBDRM_LIBRARIES}
  pthread
)

# 把本包生成的消息类型支持链接到可执行文件；ament_target_dependencies 传递 ROS2 头/库。
rosidl_target_interfaces(ros_rknn_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(ros_rknn_node rclcpp sensor_msgs std_msgs)

# 运行时 rpath：让可执行文件在自身目录找到 librknnrt.so / librga.so。
set_target_properties(ros_rknn_node PROPERTIES
  BUILD_RPATH "$ORIGIN"
  INSTALL_RPATH "$ORIGIN"
)

# ---- 安装 ----
# ros2 run 按 lib/<package>/<executable> 查找程序；模型安装到 share，私有 so 与程序同目录。
install(TARGETS ros_rknn_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY model DESTINATION share/${PROJECT_NAME})
install(FILES third_party/rknn/lib/librknnrt.so third_party/rga/lib/librga.so
        DESTINATION lib/${PROJECT_NAME})

ament_package()
