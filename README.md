# ROS_rknn

RK3588 上「摄像头采集 + IMU 采集 + YOLO(rknn) 推理 + DRM 显示」的 ROS2 Humble 应用。

一个进程内启动 3 个 ROS2 节点，通过 topic 编排整条链路；摄像头帧以 DMA-BUF fd
形式在进程内零拷贝传递，检测框 / IMU 数据走标准 ROS2 topic。

初次阅读项目请先看 [`docs/CODE_GUIDE.md`](docs/CODE_GUIDE.md)，其中从 Node、Topic、
Executor 开始讲解 ROS2，并逐步解释 RKNN 张量、量化、DFL 和 NMS。

## 1. 数据流与节点

```
                      ┌─────────────────────────────────────────────┐
  V4L2 采集            │  camera_display_node                        │
  (NV12 1920x1080) ───▶│   ├─ 发布 camera/image (Frame, DMA-BUF fd)  │
                       │   ├─ DRM 视频 plane 零拷贝显示              │
                       │   └─ 订阅 detections + imu，画 ARGB 叠加层  │
                       └──────┬──────────────────────▲──────────────┘
                              │ Frame(fd)            │ YoloResult
                              ▼                      │
                       ┌──────────────┐              │
                       │  yolo_node   │──────────────┘
                       │ RGA缩放→rknn │  发布 yolo/detections
                       └──────────────┘
                       ┌──────────────┐
                       │  imu_node    │  发布 imu/data (sensor_msgs/Imu)
                       │ sh3001 读取  │
                       └──────────────┘
```

| 节点 | Topic | 消息类型 | 说明 |
|------|-------|---------|------|
| camera_display | `camera/image` | `ros_rknn/msg/Frame` | 携带 DMA-BUF fd，零拷贝 |
| yolo | `yolo/detections` | `ros_rknn/msg/YoloResult` | 检测框（采集帧像素坐标） |
| imu | `imu/data` | `sensor_msgs/msg/Imu` | 陀螺仪 + 加速度计 |

## 2. 目录结构

```
ROS_rknn/
├── CMakeLists.txt / package.xml      # ament_cmake 包
├── msg/                              # 自定义消息
├── include/ros_rknn/                 # 头文件
│   ├── v4l2_capture.h drm_display.h  # 采集 / 显示（参考 Sound_Source_Imager）
│   ├── rga_resize.h rknn_yolo.h      # RGA 缩放 / rknn 推理
│   ├── imu_sh3001.h overlay.h font.h # IMU / 叠加绘制
│   └── imu_node.h yolo_node.h camera_display_node.h
├── src/                              # 实现
├── model/                            # yolov5s-640-640.rknn + 类别名
├── third_party/                      # rknn / rga 头与 aarch64 库
└── scripts/
```

## 3. 编译

代码在板卡 Debian 的 Ubuntu Docker 容器（已装 ROS2 Humble）里原生 aarch64 编译，
避免交叉编译 ROS2 的复杂度。容器需额外具备：

- `libdrm-dev`（DRM 头/库）：`apt-get install -y libdrm-dev`
- rknn / rga 的库已随包放在 `third_party/`（aarch64 `.so`），无需另装。

步骤（假设代码已同步到板卡，容器名 `ros2`）：

```bash
# 1) 进入容器
docker exec -it ros2 bash

# 2) 建一个 ROS2 workspace，把本包放进去
mkdir -p ~/ws/src && cd ~/ws/src
#    （把 ROS_rknn 目录内容拷贝到 ~/ws/src/ros_rknn）

# 3) 编译
cd ~/ws
source /opt/ros/humble/setup.bash
colcon build --packages-select ros_rknn

# 4) 环境
source install/setup.bash
```

## 4. 运行

```bash
cd ~/ws && source install/setup.bash
# 模型 / 类别名默认用相对路径，跑到安装目录下再启动（见下方脚本）
ros2 run ros_rknn ros_rknn_node [model_path] [label_path] [v4l2_dev] [drm_dev]
```

`scripts/run.sh` 是等价封装：先 `export LD_LIBRARY_PATH` 指向
`install/ros_rknn/lib/ros_rknn`（内含 librknnrt.so / librga.so），再在
`share/ros_rknn/model` 目录启动。

命令行参数（均可省略）：
1. 模型路径，默认 `model/yolov5s-640-640.rknn`
2. 类别文件，默认 `model/coco_80_labels_list.txt`
3. V4L2 设备，默认 `/dev/video-camera0`
4. DRM 设备，默认 `/dev/dri/card0`

查看话题：

```bash
ros2 topic list
ros2 topic echo /yolo/detections
ros2 topic echo /imu/data
```

## 5. 关键设计说明

### 5.1 零拷贝路径
- 摄像头帧经 `VIDIOC_EXPBUF` 导出 DMA-BUF fd；
- DRM 用 `drmPrimeFDToHandle + drmModeAddFB2` 直接显示该 fd（不经过 CPU）；
- YOLO 用 RGA 从同一 fd 缩放转 RGB 喂 NPU（不经过 CPU）；
- 帧通过 ROS2 topic `camera/image` 在**同一进程内**传递 fd，订阅者直接可用。

### 5.2 YOLOv5 / YOLOv8 切换
`RknnYolo` 根据模型输出数量选择匹配的后处理：3 个输出走 YOLOv5 anchor 解码，
1 个 `[1,84,8400]` 输出走 YOLOv8 融合头，9 个输出走 YOLOv8 三尺度 DFL 解码。
仓库中的 `yolov8.rknn` 属于 9 输出格式。

### 5.3 IMU sh3001
驱动把 sh3001 暴露成两个 input 设备：`sh3001_acc`（ABS_X/Y/Z）与
`sh3001_gyro`（ABS_RX/RY/RZ）。`ImuSh3001` 扫描 `/dev/input/event*` 按名匹配。

`sensor_msgs/Imu` 里目前填的是**原始值**，换算成 g / dps 需乘驱动配置量程的比例
（accel 量程 / 32768，gyro 量程 / 32768）。有需要可在 `imu_node.cpp` 里补换算。

## 6. 已知限制
- 摄像头帧在 4 个 V4L2 buffer 间轮转，yolo 推理耗时须远小于 4 帧周期（本链路
  推理 ~10-30ms，远低于 30fps 下的 133ms），故 fd 生命周期安全；若换更慢模型，
  需加 buffer 引用计数做帧在飞保护。
- `camera/image` 依赖「同进程」语义（fd 不跨进程），因此三个节点合在一个可执行
  文件里运行；若拆成多进程，需改用零拷贝共享内存或序列化传输。
