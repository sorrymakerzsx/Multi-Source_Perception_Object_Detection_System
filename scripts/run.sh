#!/usr/bin/env bash
# 在板卡容器内运行（假设已 colcon build 完成，在 ~/ws 下执行）。
# 处理两点：
#   1) 把随包安装的 librknnrt.so / librga.so 加入 LD_LIBRARY_PATH；
#   2) 切到模型目录，让默认的相对路径 model/... 生效。
# 可追加与 ros_rknn_node 相同的位置参数：model、label、v4l2_dev、drm_dev。
set -e

WS="$(dirname "$0")/../.."        # workspace 根
source /opt/ros/humble/setup.bash
# workspace setup 负责让 ros2 run 和 rosidl 找到 ros_rknn 包及自定义消息。
source "$WS/install/setup.bash"

export LD_LIBRARY_PATH="$WS/install/ros_rknn/lib/ros_rknn:$LD_LIBRARY_PATH"

cd "$WS/install/ros_rknn/share/ros_rknn"
# exec 让节点继承脚本进程 PID/信号，Ctrl+C 可直接到达 rclcpp。
exec ros2 run ros_rknn ros_rknn_node "$@"
