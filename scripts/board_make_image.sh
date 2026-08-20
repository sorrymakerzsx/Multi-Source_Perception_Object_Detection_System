#!/usr/bin/env bash
# 一次性构建派生镜像 ros:humble-libdrm（含 libdrm 运行时 + 开发头），供 build/run 复用。
# 输入：无。前提：ros:humble 基础镜像已拉取，板卡能访问 Ubuntu 软件源。
# 该脚本只安装 libdrm-dev，不把项目代码固化进镜像，代码始终由 workspace 挂载。
set -e
IMG=ros:humble-libdrm

# 幂等检查：镜像已存在就不重复下载软件包。
if docker image inspect "$IMG" >/dev/null 2>&1; then
    echo ">>> $IMG 已存在"
    exit 0
fi

echo ">>> 构建 $IMG ..."
# 强制 apt 使用 IPv4，规避部分手机热点能解析 IPv6 但无法建立 IPv6 连接的问题。
docker run --name tmp_ros_libdrm --network host ros:humble bash -c '
set -e
apt-get update -qq -o Acquire::ForceIPv4=true
apt-get install -y -qq -o Acquire::ForceIPv4=true libdrm-dev
'
# 把安装完成的临时容器提交成可重复使用的本地镜像，再删除临时容器。
docker commit tmp_ros_libdrm "$IMG" >/dev/null
docker rm tmp_ros_libdrm >/dev/null
echo ">>> $IMG 构建完成"
