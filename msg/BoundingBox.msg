# 一个检测框。坐标系原点位于摄像头采集帧左上角，单位为像素：
# (xmin, ymin) 是左上角，(xmax, ymax) 是右下角；不是 0~1 归一化坐标。
int32  class_id      # COCO 类别 id
float64 score        # 置信度 0~1
float64 xmin         # 左边界 x
float64 ymin         # 上边界 y
float64 xmax         # 右边界 x
float64 ymax         # 下边界 y
