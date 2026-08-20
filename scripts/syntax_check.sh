#!/usr/bin/env bash
# 用 atk-dlrk3588 交叉编译器对硬件层（非 ROS2 部分）做语法检查。
# 在 WSL Ubuntu-22.04 里执行，用于在无 ROS2 环境时快速发现编译错误。
# 该脚本使用 -fsyntax-only，不生成目标文件；ROS2 节点仍需用 colcon 完整验证。
set -e

TC=/opt/atk-dlrk3588-toolchain  # 正点原子 RK3588 aarch64 Buildroot 工具链
CXX=$TC/bin/aarch64-buildroot-linux-gnu-g++
SYS=$TC/aarch64-buildroot-linux-gnu/sysroot

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
INC="-I$ROOT/include -I$ROOT/third_party/rknn/include -I$ROOT/third_party/rga/include \
     -I$SYS/usr/include/libdrm -I$SYS/usr/include/drm"
FLAGS="-std=c++17 -Wall -fsyntax-only $INC"

# 这里只列出不依赖 rclcpp/rosidl 生成头的六个底层实现。
for f in v4l2_capture drm_display rga_resize rknn_yolo imu_sh3001 overlay; do
    echo "=== $f.cpp ==="
    $CXX $FLAGS "$ROOT/src/$f.cpp"
done
echo "=== syntax check OK ==="
