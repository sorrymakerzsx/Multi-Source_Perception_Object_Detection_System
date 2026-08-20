# ROS_rknn 项目介绍与代码解读

本文面向已经了解 V4L2/DRM、但刚开始接触 ROS2 与 RKNN 的开发者。阅读完后应能回答：

- 三个 ROS2 节点分别做什么，Topic 如何把它们串起来；
- 一帧图像如何从摄像头进入 NPU，再把检测框画回屏幕；
- `.rknn` 模型如何加载、输入、执行、取输出和释放；
- YOLOv8 的 9 路输出为什么需要 DFL 解码，以及 NMS 在哪里完成；
- 每个自有文件在工程中的职责是什么。

> 本文所说的“零拷贝”主要指 1920×1080 NV12 像素没有装入 ROS 消息复制，DRM 和 RGA
> 直接使用 V4L2 导出的 DMA-BUF。`Frame.msg` 本身仍是一条很小的 ROS2 消息。

---

## 1. 项目目标

项目运行在 RK3588 上，将以下功能组成实时处理流水线：

1. V4L2 采集 NV12 1920×1080 摄像头帧；
2. Linux input 子系统读取 SH3001 加速度计和陀螺仪；
3. RGA 把 NV12 帧缩放并转换为 RGB888；
4. RKNN Runtime 调用 RK3588 NPU 执行 YOLOv5/YOLOv8；
5. CPU 完成张量解码、置信度过滤、DFL 和 NMS；
6. DRM/KMS 显示原始视频，并用 ARGB Plane 叠加检测框、FPS 和 IMU 数据；
7. ROS2 Humble 用 Node、Topic 和 Message 组织各模块。

最终程序只有一个可执行文件 `ros_rknn_node`，但其中创建了三个逻辑独立的 ROS2 Node。

---

## 2. 系统总体架构

```text
┌──────────────────────── ros_rknn_node：一个 Linux 进程 ────────────────────────┐
│                                                                                │
│  独立采集线程                         MultiThreadedExecutor 线程池               │
│                                                                                │
│  ┌──────────────────────┐  camera/image   ┌───────────────────────────────┐     │
│  │ camera_display Node  │ ──────────────▶ │ yolo Node                     │     │
│  │ V4L2 + DRM + overlay │  Frame 元数据    │ DMA-BUF fd → RGA → RKNN       │     │
│  │                      │ ◀────────────── │ → 张量解码 → NMS              │     │
│  │ 订阅检测框和 IMU     │  YoloResult     └───────────────────────────────┘     │
│  └──────────────────────┘                                                      │
│             ▲                                                                  │
│             │ imu/data                                                        │
│  ┌──────────┴───────────┐                                                      │
│  │ imu Node             │                                                      │
│  │ 10 ms Timer          │                                                      │
│  │ SH3001 → Imu message │                                                      │
│  └──────────────────────┘                                                      │
└────────────────────────────────────────────────────────────────────────────────┘
```

三个 Topic 的关系如下：

|        Topic      |         消息类型           |       发布者     |     订阅者       |            内容                |
|---                |---                        |      ---         |---              |---                            |
| `camera/image`    |  `ros_rknn/msg/Frame`     | `camera_display` |       `yolo`     | 帧号、尺寸、stride、DMA-BUF fd |
| `yolo/detections` | `ros_rknn/msg/YoloResult` |       `yolo`     | `camera_display` |   当前推理结果中的全部检测框   |
|     `imu/data`    |  `sensor_msgs/msg/Imu`    |       `imu`      | `camera_display` | SH3001 加速度计和陀螺仪原始值   |

### 2.1 模块分层

```text
应用编排层：main.cpp
    │
ROS2 节点层：CameraDisplayNode / YoloNode / ImuNode
    │
功能封装层：V4l2Capture / DrmDisplay / RknnYolo / RgaResizer / ImuSh3001
    │
系统与硬件：V4L2 / DRM-KMS / Linux input / RGA / RKNN Runtime / RK3588 NPU
```

节点层负责“什么时候调用、发布什么、订阅什么”；硬件和算法细节放在功能封装层。

---

## 3. ROS2 入门：本项目用了什么

### 3.1 Node：具有独立职责的功能单元

ROS2 的 Node 可以理解为一个有名字的模块。本项目创建三个 Node：

```cpp
auto imu_node = std::make_shared<ros_rknn::ImuNode>(opts);
auto yolo_node = std::make_shared<ros_rknn::YoloNode>(opts);
auto display_node = std::make_shared<ros_rknn::CameraDisplayNode>(opts);
```

它们都继承 `rclcpp::Node`。Node 不等于进程：ROS2 允许一个进程组合多个 Node，也允许
不同进程或机器上的 Node 通过 DDS 通信。本项目选择单进程，是因为 `Frame.msg` 中的
DMA-BUF fd 只有在同一个 Linux 进程的文件描述符表中才有意义。

### 3.2 Publisher、Subscription 与 Topic

Publisher 向 Topic 发布消息：

```cpp
pub_ = create_publisher<ros_rknn::msg::YoloResult>("yolo/detections", 10);
pub_->publish(*result);
```

Subscription 订阅 Topic。新消息到达时，Executor 调用 callback：

```cpp
sub_ = create_subscription<ros_rknn::msg::Frame>(
    "camera/image", 10,
    std::bind(&YoloNode::frame_callback, this, std::placeholders::_1));
```

这里的 `10` 是简化写法的 QoS 队列深度：来不及处理时最多保留 10 条消息。它不是线程数，
也不是帧率。Topic 让模块不必互相持有对象或直接调用成员函数。

### 3.3 Message：Topic 上传输的数据结构

```text
Frame.msg
  ├─ seq / buffer_index
  ├─ dma_fd
  └─ width / height / stride

BoundingBox.msg
  ├─ class_id / score
  └─ xmin / ymin / xmax / ymax

YoloResult.msg
  ├─ std_msgs/Header
  └─ BoundingBox[] boxes
```

`rosidl_generate_interfaces()` 在编译阶段读取 `.msg` 并生成 C/C++ 类型支持，所以源码才能
包含 `ros_rknn/msg/frame.hpp` 等生成头文件。`package.xml` 声明消息依赖，`CMakeLists.txt`
负责执行生成并把类型支持链接到可执行文件。

### 3.4 Callback、Timer 与 Executor

Callback 是“事件到达时执行的函数”：

- `YoloNode::frame_callback()`：收到帧描述后执行推理；
- `CameraDisplayNode::yolo_callback()`：收到检测结果后保存最新框；
- `CameraDisplayNode::imu_callback()`：收到 IMU 后保存最新采样。

IMU Node 使用 10 ms Wall Timer 周期读取并发布。Timer 只表示应用尝试读取的频率，真实数据率
仍取决于 SH3001 驱动 ODR。

真正执行这些回调的是 Executor：

```cpp
rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
exec.add_node(imu_node);
exec.add_node(yolo_node);
exec.add_node(display_node);
exec.spin();
```

4 线程 Executor 允许耗时的 YOLO 回调与 IMU Timer、结果接收回调并发执行。V4L2 循环会阻塞
在 `select()`，因此 `main.cpp` 另建一个 `std::thread` 运行它。

### 3.5 intra-process 与 DMA-BUF fd 的边界

```cpp
rclcpp::NodeOptions opts;
opts.use_intra_process_comms(true);
```

intra-process 通信让同一进程中的 Node 避开 DDS 网络序列化路径，减少 ROS 消息复制。但本项目
真正的大数据优化是：`Frame.msg` 不携带 NV12 像素，只携带 `dma_fd` 整数。

必须牢记：

- fd 是当前 Linux 进程文件描述符表中的索引；
- 同一进程中的 `yolo` 可以直接把它交给 RGA；
- 如果把 `yolo` 拆成另一个进程、容器或机器，只发送整数 fd 是无效的；
- 跨进程应使用 Unix Domain Socket 的 `SCM_RIGHTS`、共享内存或 ROS 图像消息；
- V4L2 buffer 重新 `QBUF` 后可能再次被摄像头写入，严格生产实现应增加 ownership、完成确认
  或同步 fence；当前代码依靠多缓冲轮转完成演示链路。

---

## 4. RKNN 入门：从模型到检测框

### 4.1 RKNN、NPU 和 RGA 的分工

| 名称 | 本项目中的职责 |
|---|---|
| `.rknn` 模型 | 经 RKNN-Toolkit2 针对 RK3588 转换/量化的模型文件 |
| `librknnrt.so` | 板端 Runtime，加载模型并向 NPU 提交推理任务 |
| RK3588 NPU | 执行卷积、激活等神经网络算子 |
| RGA | 加速 NV12→RGB888 和 1920×1080→640×640 |
| CPU 后处理 | 反量化、YOLO 解码、DFL、IoU 和 NMS |

摄像头是 NV12 1920×1080，而模型通常要求 RGB888 640×640。`RgaResizer` 先做预处理，
再由 `RknnYolo` 调用 RKNN Runtime。

### 4.2 RKNN Runtime 生命周期

初始化阶段：

1. 读入 `.rknn` 文件；
2. `rknn_init()` 创建 `rknn_context`；
3. `rknn_query(RKNN_QUERY_IN_OUT_NUM)` 查询输入/输出数量；
4. `rknn_query(...ATTR)` 查询张量维度、布局、类型和量化参数；
5. 根据模型输入尺寸分配 RGB 缓冲并配置 RGA。

每帧推理阶段：

```text
DMA-BUF fd
  → RGA：NV12 1920×1080 转 RGB888 640×640
  → rknn_inputs_set() 描述输入
  → rknn_run() 执行 NPU 推理
  → rknn_outputs_get() 取得输出张量
  → YOLO 解码、过滤、NMS、坐标缩放
  → rknn_outputs_release() 归还输出
```

退出时 `rknn_destroy()` 销毁 context，再释放属性数组和 RGB 缓冲。

### 4.3 NHWC、NCHW 与输入格式

- NHWC：`[batch, height, width, channel]`，例如 `[1,640,640,3]`；
- NCHW：`[batch, channel, height, width]`，例如 `[1,3,640,640]`。

初始化必须检查 `input_attrs_[0].fmt` 后再读取正确维度。本项目提交的是 NHWC UINT8 RGB888。

### 4.4 INT8 量化与反量化

RKNN 输出属性提供 zero point `zp` 和缩放因子 `scale`。反量化公式为：

```text
float_value = (int8_value - zero_point) × scale
```

`deqnt_affine()` 实现该公式。YOLOv5 三输出和 YOLOv8 九输出由 CPU 手动反量化；单输出融合头
设置 `want_float=1`，由 RKNN Runtime 返回 float。

### 4.5 三种 YOLO 后处理

代码根据 `io_num_.n_output` 分派：

| 输出数 | 输出形式 | 后处理函数 |
|---:|---|---|
| 3 | YOLOv5 三个 stride 检测头，含 anchors | `postprocess_yolov5()` |
| 1 | YOLOv8 融合输出 `[1,84,8400]` | `postprocess_yolov8()` |
| 9 | YOLOv8 三尺度未融合 DFL 输出 | `postprocess_yolov8_dfl()` |

三条分支最终都生成统一的 `std::vector<Detection>`，由 `YoloNode` 转成 ROS2 消息。

### 4.6 YOLOv8 九路输出与 DFL

| stride | 网格 | reg | cls | score_sum |
|---:|---:|---|---|---|
| 8 | 80×80 | `[1,64,80,80]` | `[1,80,80,80]` | `[1,1,80,80]` |
| 16 | 40×40 | `[1,64,40,40]` | `[1,80,40,40]` | `[1,1,40,40]` |
| 32 | 20×20 | `[1,64,20,20]` | `[1,80,20,20]` | `[1,1,20,20]` |

总输出数是 `3 个尺度 × 3 个张量 = 9`。`reg` 的 64 通道不是直接的 xywh，而是四条边
各自的 16 个分布 bin：`left[16] + top[16] + right[16] + bottom[16]`。

`compute_dfl()` 对每组做 softmax，再以 bin 下标 `0..15` 加权求期望，得到四条边到网格中心
的连续距离。网格 `(j,i)`、stride 为 `s` 时：

```text
x1 = (-left  + j + 0.5) × s
y1 = (-top   + i + 0.5) × s
x2 = ( right + j + 0.5) × s
y2 = (bottom + i + 0.5) × s
```

`score_sum` 用于快速排除没有目标的网格；通过后扫描 80 个 cls 通道，取最大类别分数。

### 4.7 IoU 与 NMS

同一目标通常产生多个重叠候选框。NMS 会：

1. 按 score 从高到低排序；
2. 保留当前最高分框；
3. 只在同类别候选框之间计算 IoU；
4. 抑制 IoU 大于 `0.45` 的低分框；
5. 继续处理剩余框。

置信度阈值是 `0.25`。阈值和 NMS 常量位于 `rknn_yolo.cpp` 顶部。

---

## 5. 一帧图像的完整时序

```text
采集线程             camera_display       yolo 回调 / NPU        display 回调
   │                        │                    │                    │
   ├─ VIDIOC_DQBUF ────────▶│                    │                    │
   │                        ├─ 发布 Frame(fd) ──▶│                    │
   │                        ├─ DRM 显示原始帧    ├─ RGA 预处理        │
   │                        ├─ 画上次检测结果    ├─ rknn_run         │
   │                        ├─ VIDIOC_QBUF       ├─ 解码 + NMS       │
   │                        │                    ├─ YoloResult ─────▶│
   │                        │                    │                    ├─ 保存最新框
   ├─ 下一帧 DQBUF ────────▶│                    │                    │
   │                        └─ 下一帧画最新框 ◀──────────────────────┘
```

检测与显示异步运行：当前视频帧不会等待推理结束。显示线程每帧读取最近一次完成的检测结果，
因此画面保持流畅，但检测框可能比当前视频晚若干帧。

---

## 6. 线程与共享数据

| 执行位置 | 主要任务 | 共享数据 |
|---|---|---|
| 采集 `std::thread` | DQBUF、发布 Frame、DRM、overlay、QBUF | 读取 `boxes_`、`imu_sample_` |
| Executor 线程 | YOLO Frame callback | RKNN context、RGB buffer |
| Executor 线程 | 检测结果 callback | 写 `boxes_` |
| Executor 线程 | IMU Timer callback | SH3001 fd、`sample_` |
| Executor 线程 | IMU callback | 写 `imu_sample_` |

`CameraDisplayNode::mtx_` 保护检测框和 IMU 最新值；`running_` 是原子退出标志。

---

## 7. 文件职责索引

### 7.1 构建、消息和文档

| 文件 | 作用 |
|---|---|
| `CMakeLists.txt` | 生成消息，编译源码，链接 ROS2/RKNN/RGA/DRM，安装产物 |
| `package.xml` | ROS2 包元数据及 build/runtime 依赖 |
| `README.md` | 环境、构建、运行和参数速查 |
| `msg/Frame.msg` | 进程内帧描述，核心字段是 DMA-BUF fd |
| `msg/BoundingBox.msg` | 单个目标的类别、置信度和像素坐标 |
| `msg/YoloResult.msg` | 带时间戳的一帧检测框数组 |

### 7.2 ROS2 节点与入口

| 文件 | 作用 |
|---|---|
| `src/main.cpp` | 初始化 ROS2，创建 Node，启动采集线程和 Executor，处理退出 |
| `src/camera_display_node.cpp` | 编排 V4L2/DRM，发布 Frame，订阅并绘制检测框/IMU |
| `src/yolo_node.cpp` | 把 Frame Topic 转换成一次 RKNN 推理并发布结果 |
| `src/imu_node.cpp` | Timer 读取 SH3001 并发布 `sensor_msgs/Imu` |

同名 `.h` 声明节点类、Publisher、Subscription、Timer 和共享状态。

### 7.3 硬件与算法封装

| 文件 | 作用 |
|---|---|
| `src/v4l2_capture.cpp` | MPLANE/MMAP 采集、DMA-BUF 导出、DQBUF/QBUF |
| `src/drm_display.cpp` | KMS 资源枚举、DMA-BUF 导入、NV12/ARGB 双 Plane |
| `src/rga_resize.cpp` | RGA 完成 NV12→RGB888 与输入尺寸缩放 |
| `src/rknn_yolo.cpp` | RKNN 生命周期、三类 YOLO 后处理、DFL、IoU、NMS |
| `src/imu_sh3001.cpp` | 发现 input 设备并合并加速度/陀螺事件 |
| `src/overlay.cpp` | ARGB buffer 画框、填充和位图文字 |
| `include/ros_rknn/common.h` | 默认设备、分辨率及公共 buffer 结构 |
| `include/ros_rknn/font.h` | ASCII 8×8 位图字体数据 |

### 7.4 部署脚本

| 文件 | 作用 |
|---|---|
| `scripts/board_make_image.sh` | 制作含 libdrm 的 ROS2 派生镜像 |
| `scripts/board_build.sh` | 在板卡 Docker 中执行 `colcon build` |
| `scripts/board_run.sh` | 释放 DRM 并以特权容器运行程序 |
| `scripts/build.sh` | 已进入 ROS2 容器时的构建入口 |
| `scripts/run.sh` | 已进入 ROS2 容器时的运行入口 |
| `scripts/syntax_check.sh` | 用 RK3588 交叉工具链检查硬件层 C++ 语法 |

`third_party/` 是 Rockchip 原厂头文件和动态库；`model/` 存放模型及标签，不直接修改。

---

## 8. 建议阅读顺序

学习 ROS2：`msg/*.msg` → `main.cpp` → `yolo_node.cpp` → `imu_node.cpp` →
`camera_display_node.cpp` → `CMakeLists.txt` / `package.xml`。

学习 RKNN：`rknn_yolo.h` → `rga_resize.cpp` → `RknnYolo::init()` →
`RknnYolo::detect()` → `postprocess_yolov8_dfl()` → `compute_dfl()` / `nms()`。

---

## 9. 构建、运行和 ROS2 检查

```bash
sh /root/ws/board_make_image.sh
sh /root/ws/board_build.sh
sh /root/ws/board_run.sh
sh /root/ws/board_run.sh /ws/install/ros_rknn/share/ros_rknn/model/yolov8.rknn
```

```bash
ros2 node list
ros2 topic list
ros2 topic info /yolo/detections
ros2 topic echo /imu/data
ros2 interface show ros_rknn/msg/Frame
ros2 interface show ros_rknn/msg/YoloResult
```
