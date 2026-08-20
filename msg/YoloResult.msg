# 一次 YOLO 推理的全部检测框。空数组表示本帧没有通过阈值/NMS 的目标。
std_msgs/Header header  # stamp 为结果发布时间；frame_id 当前固定为 "camera"
BoundingBox[] boxes     # 坐标均已换算回摄像头采集帧像素坐标
