#!/usr/bin/env bash
# 在板卡（Debian 宿主）上运行：释放显示 → 在 ros:humble-libdrm 容器里启动 ROS_rknn 节点。
# 参数：$1 模型路径，$2 标签路径；路径必须是“容器内路径”。
# 固定设备：宿主 /dev/video-camera0 对应真实 videoN，DRM 使用 /dev/dri/card0。
set -e

WS=/root/ws
# 注意：模型/标签路径是“容器内”的路径（宿主 /root/ws 被挂载为容器内 /ws）。
MODEL="${1:-/ws/install/ros_rknn/share/ros_rknn/model/yolov5s-640-640.rknn}"
LABEL="${2:-/ws/install/ros_rknn/share/ros_rknn/model/coco_80_labels_list.txt}"

# 容器里没有 /dev/video-camera0 这个软链（特权模式只映射真实节点），
# 在宿主上解析出真实设备（video31）再传进去。
V4L2_DEV="$(readlink -f /dev/video-camera0)"
echo ">>> V4L2 设备解析为: $V4L2_DEV"

# 1) 释放显示（停掉 LightDM / Xorg，让 DRM 独占）
echo ">>> 停止 LightDM / Xorg ..."
service lightdm stop 2>/dev/null || true
sleep 1
killall Xorg 2>/dev/null || true
sleep 1

# 2) 特权模式暴露硬件设备；host 网络和共享 /dev/shm 让 ROS2 DDS 进程内/外工具可通信。
echo ">>> 启动 ros_rknn_node ..."
docker run --rm --privileged --network host \
    -v /dev/shm:/dev/shm \
    -v "$WS":/ws \
    ros:humble-libdrm bash -c '
# 先加载 ROS2 基础环境，再加载本 workspace 的包索引和消息类型支持。
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
# 安装目录中的 librknnrt/librga 与可执行文件同版本，优先加入动态库查找路径。
export LD_LIBRARY_PATH=/ws/install/ros_rknn/lib/ros_rknn:$LD_LIBRARY_PATH
exec /ws/install/ros_rknn/lib/ros_rknn/ros_rknn_node '"$MODEL"' '"$LABEL"' '"$V4L2_DEV"' /dev/dri/card0
'
