# 摄像头采集帧的“零拷贝”描述。
# dma_fd 是 V4L2 导出的 DMA-BUF fd；本包所有 node 运行在同一进程内，
# 因此 fd 对订阅者（yolo / display）直接有效，无需序列化像素数据。
# 警告：fd 只是进程内描述符表的索引，不能把本消息直接发给其他进程/机器使用。
uint32 seq          # 单调递增的帧号
uint32 buffer_index # V4L2 buffer 索引
int32  dma_fd       # DMA-BUF fd
uint32 width        # NV12 有效图像宽度
uint32 height       # NV12 有效图像高度
uint32 stride       # NV12 行跨距（bytesperline）
