#!/usr/bin/env bash
# 在板卡 Ubuntu 容器内编译（假设已进入容器，且 ROS2 Humble 已安装）。
# 用法：把 ROS_rknn 目录拷贝到 ~/ws/src/ros_rknn 后，在 ~/ws 下执行本脚本。
# 额外参数原样传给 colcon，例如：./scripts/build.sh --cmake-args -DCMAKE_BUILD_TYPE=Debug
set -e

# setup.bash 把 ament/rosidl/rclcpp 的 CMake 包路径加入当前 shell 环境。
source /opt/ros/humble/setup.bash

cd "$(dirname "$0")/../.."   # 回到 workspace 根（脚本放在 src/ros_rknn/scripts）

# 只构建本包，避免 workspace 中其他包影响调试时间和结果。
colcon build --packages-select ros_rknn "$@"
