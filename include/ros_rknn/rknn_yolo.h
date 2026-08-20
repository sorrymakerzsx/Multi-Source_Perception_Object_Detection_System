/**
 * @file rknn_yolo.h
 * @brief RKNN YOLO 推理封装：预处理、Runtime 生命周期和三类检测头后处理。
 *
 * 流程：采集帧(DMA-BUF fd) -> RGA 缩放转 RGB -> rknn_inputs_set -> rknn_run
 *       -> rknn_outputs_get -> 后处理 -> 检测框列表。
 *
 * 按模型输出个数自动选择：
 *   - YOLOv5：3 个 int8 输出，手动反量化 + anchor 解码；
 *   - YOLOv8 融合头：1 个 float 输出 [1,84,8400]；
 *   - YOLOv8 DFL：9 个 int8 输出，3 个尺度各含 reg/cls/score_sum。
 */
#ifndef ROS_RKNN_RKNN_YOLO_H
#define ROS_RKNN_RKNN_YOLO_H

#include <cstdint>
#include <string>
#include <vector>

#include "rknn_api.h"

#include "ros_rknn/rga_resize.h"

namespace ros_rknn {

struct Detection {
    // 坐标最终统一为摄像头采集帧的像素坐标，而不是 640x640 模型坐标。
    float xmin = 0.f;
    float ymin = 0.f;
    float xmax = 0.f;
    float ymax = 0.f;
    float score = 0.f;
    int class_id = 0;
};

class RknnYolo {
public:
    RknnYolo() = default;
    ~RknnYolo() { release(); }

    RknnYolo(const RknnYolo &) = delete;
    RknnYolo &operator=(const RknnYolo &) = delete;

    // model_path：.rknn 模型；label_path：类别名文件（每行一个类）；
    // src_w/src_h/src_stride：采集帧分辨率与 NV12 行跨距（RGA 输入）。
    bool init(const std::string &model_path, const std::string &label_path,
              uint32_t src_w, uint32_t src_h, uint32_t src_stride);

    // 对 src_fd 指向的 NV12 帧做一次推理，输出检测框（坐标为采集帧像素坐标）。
    bool detect(int src_fd, std::vector<Detection> &out);

    // 销毁 RKNN context 和本类拥有的 CPU 缓冲；可重复调用。
    void release();

    int model_width() const { return model_w_; }
    int model_height() const { return model_h_; }

private:
    // 标签只用于扩展/显示准备；加载失败不影响按 class_id 推理。
    bool load_labels(const std::string &path);
    // 三个函数分别对应 3/1/9 输出模型，均生成统一 Detection 并完成 NMS/坐标缩放。
    bool postprocess_yolov5(std::vector<Detection> &out);
    bool postprocess_yolov8(std::vector<Detection> &out);       // 1 输出（融合头）
    bool postprocess_yolov8_dfl(std::vector<Detection> &out);   // 9 输出（DFL 分布）

    // RKNN Runtime 资源与 rknn_query() 得到的模型元数据。
    rknn_context ctx_ = 0;
    rknn_input_output_num io_num_{};
    rknn_tensor_attr *in_attrs_ = nullptr;
    rknn_tensor_attr *out_attrs_ = nullptr;

    // 模型输入尺寸和每帧 RGB888 输入缓冲大小。
    int model_w_ = 0;
    int model_h_ = 0;
    int model_ch_ = 0;
    size_t input_size_ = 0;
    int num_outputs_ = 0;
    uint32_t src_w_ = 0;
    uint32_t src_h_ = 0;

    // 预处理器以及每个量化输出张量独立的 affine 量化参数。
    RgaResizer resizer_;
    std::vector<std::string> labels_;
    std::vector<float> out_scales_;
    std::vector<int32_t> out_zps_;

    uint8_t *rgb_buf_ = nullptr;       // RGA 输出的 RGB888，布局为 NHWC UINT8
    std::vector<rknn_output> outputs_; // rknn_outputs_get() 填写的一次推理输出句柄
};

}  // namespace ros_rknn

#endif  // ROS_RKNN_RKNN_YOLO_H
