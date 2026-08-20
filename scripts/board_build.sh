#!/usr/bin/env bash
# 在板卡（Debian 宿主）上执行：用 ros:humble 容器编译 ROS_rknn。
# 前提：dockerd 已启动、代码已推到 /root/ws/src/ros_rknn、ros:humble 镜像已就位。
# 输入：无位置参数。输出：/root/ws/build、install、log，以及安装后的 ros_rknn_node。
# ros:humble-libdrm 由 board_make_image.sh 一次性创建，本脚本不会修改宿主系统依赖。
set -e

WS=/root/ws  # Debian 宿主 workspace；以 bind mount 映射为容器内 /ws

echo ">>> colcon build ..."
# --rm：编译结束删除临时容器；build/install/log 通过挂载持久化到宿主。
docker run --rm --network host -v "$WS":/ws ros:humble-libdrm bash -c '
set -e
source /opt/ros/humble/setup.bash
cd /ws
colcon build --packages-select ros_rknn --event-handlers console_direct+
'

echo "=== BUILD DONE ==="
ls -la /root/ws/install/ros_rknn/lib/ros_rknn/ 2>/dev/null
