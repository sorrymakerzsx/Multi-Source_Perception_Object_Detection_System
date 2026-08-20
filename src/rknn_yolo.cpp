/**
 * @file rknn_yolo.cpp
 * @brief RKNN YOLO 推理核心：RGA 预处理、NPU 执行、三种输出解码和分类别 NMS。
 *
 * RKNN Runtime 只负责执行模型并返回张量；张量代表什么由模型导出方式决定。因此本文件
 * 必须根据输出数量/布局选择匹配的 YOLO 后处理，不能只根据模型文件名判断。
 */
#include "ros_rknn/rknn_yolo.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>

#include "rknn_api.h"

namespace ros_rknn {

namespace {

// 候选框置信度阈值与 NMS IoU 阈值。两者分别控制“是否成为候选”和“重叠框是否被抑制”。
constexpr float kConfThreshold = 0.25f;
constexpr float kNmsThreshold = 0.45f;
constexpr int kCocoClassNum = 80;

inline float deqnt_affine(int8_t q, int32_t zp, float scale) {
    // RKNN affine 量化反变换：real = (quantized - zero_point) * scale。
    return (static_cast<float>(q) - static_cast<float>(zp)) * scale;
}

// DFL（Distribution Focal Loss）解码：对 dfl_len 个 bin 做 softmax 后按索引加权求和，
// 得到 box 的单边距离（0 ~ dfl_len-1 之间的连续值）。
void compute_dfl(const float *tensor, int dfl_len, float *box4) {
    // tensor 的连续布局为 left[16], top[16], right[16], bottom[16]。
    for (int b = 0; b < 4; ++b) {
        float exp_t[16];
        float exp_sum = 0.f;
        for (int i = 0; i < dfl_len; ++i) {
            exp_t[i] = std::exp(tensor[i + b * dfl_len]);
            exp_sum += exp_t[i];
        }
        // softmax 后以 bin 下标求数学期望，把离散分布还原成连续边距。
        float acc = 0.f;
        for (int i = 0; i < dfl_len; ++i) {
            acc += (exp_t[i] / exp_sum) * i;
        }
        box4[b] = acc;
    }
}

float iou(const Detection &a, const Detection &b) {
    // IoU = 交集面积 / 并集面积；无重叠时宽或高被 clamp 为 0。
    float w = std::max(0.f, std::min(a.xmax, b.xmax) - std::max(a.xmin, b.xmin));
    float h = std::max(0.f, std::min(a.ymax, b.ymax) - std::max(a.ymin, b.ymin));
    float inter = w * h;
    float area_a = (a.xmax - a.xmin) * (a.ymax - a.ymin);
    float area_b = (b.xmax - b.xmin) * (b.ymax - b.ymin);
    float uni = area_a + area_b - inter;
    return uni <= 0.f ? 0.f : inter / uni;
}

// 按类别做 NMS，返回保留的框。
void nms(std::vector<Detection> &cands, std::vector<Detection> &out, float thresh) {
    // 先排序可保证同一目标的高分框优先保留。
    std::sort(cands.begin(), cands.end(),
              [](const Detection &a, const Detection &b) { return a.score > b.score; });
    std::vector<bool> suppressed(cands.size(), false);
    for (size_t i = 0; i < cands.size(); ++i) {
        if (suppressed[i]) continue;
        for (size_t j = i + 1; j < cands.size(); ++j) {
            // 分类别 NMS：不同类别即使重叠也互不抑制。
            if (suppressed[j] || cands[j].class_id != cands[i].class_id) continue;
            if (iou(cands[i], cands[j]) > thresh) {
                suppressed[j] = true;
            }
        }
    }
    for (size_t i = 0; i < cands.size(); ++i) {
        if (!suppressed[i]) out.push_back(cands[i]);
    }
}

}  // namespace

bool RknnYolo::load_labels(const std::string &path) {
    // 每行对应一个 class_id。当前 overlay 显示 class_id，但保留标签供后续显示类别名扩展。
    std::ifstream f(path);
    if (!f.is_open()) {
        std::cerr << "[yolo] warning: cannot open label file " << path
                  << ", will use class ids only" << std::endl;
        return false;
    }
    std::string line;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        labels_.push_back(line);
    }
    return true;
}

bool RknnYolo::init(const std::string &model_path, const std::string &label_path,
                    uint32_t src_w, uint32_t src_h, uint32_t src_stride) {
    // 源尺寸用于把 640x640 等模型坐标映射回摄像头坐标。
    src_w_ = src_w;
    src_h_ = src_h;

    // 阶段 1：把完整 .rknn 文件读入内存。rknn_init() 在返回前解析模型内容。
    std::ifstream f(model_path, std::ios::binary);
    if (!f.is_open()) {
        std::cerr << "[yolo] cannot open model " << model_path << std::endl;
        return false;
    }
    std::vector<char> model_data((std::istreambuf_iterator<char>(f)),
                                 std::istreambuf_iterator<char>());
    if (model_data.empty()) {
        std::cerr << "[yolo] empty model" << std::endl;
        return false;
    }

    // 阶段 2：创建 Runtime context。后续 inputs/run/outputs 都通过 ctx_ 关联同一个模型。
    int ret = rknn_init(&ctx_, model_data.data(), model_data.size(), 0, nullptr);
    if (ret < 0) {
        std::cerr << "[yolo] rknn_init failed: " << ret << std::endl;
        return false;
    }

    // 阶段 3：查询张量数量。输出数量也是选择 YOLO 后处理格式的依据。
    ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num_, sizeof(io_num_));
    if (ret < 0) {
        std::cerr << "[yolo] rknn_query IN_OUT_NUM failed: " << ret << std::endl;
        release();
        return false;
    }

    // 每个 attr 包含 dims、fmt、type、size、scale、zp 等模型接口契约。
    in_attrs_ = new rknn_tensor_attr[io_num_.n_input]();
    for (uint32_t i = 0; i < io_num_.n_input; ++i) {
        in_attrs_[i].index = i;
        if (rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &in_attrs_[i],
                       sizeof(rknn_tensor_attr)) < 0) {
            std::cerr << "[yolo] query input attr failed" << std::endl;
            release();
            return false;
        }
    }

    // 输出张量可能各自具有不同 scale/zp，必须逐个查询，不能共用第一组量化参数。
    out_attrs_ = new rknn_tensor_attr[io_num_.n_output]();
    for (uint32_t i = 0; i < io_num_.n_output; ++i) {
        out_attrs_[i].index = i;
        if (rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &out_attrs_[i],
                       sizeof(rknn_tensor_attr)) < 0) {
            std::cerr << "[yolo] query output attr failed" << std::endl;
            release();
            return false;
        }
        // 打印形状和量化参数是判断模型导出格式、排查错误后处理最直接的方法。
        std::cout << "[yolo] output[" << i << "] dims=[";
        for (int d = 0; d < out_attrs_[i].n_dims; ++d) {
            std::cout << (d ? "," : "") << out_attrs_[i].dims[d];
        }
        std::cout << "] fmt=" << out_attrs_[i].fmt
                  << " scale=" << out_attrs_[i].scale
                  << " zp=" << out_attrs_[i].zp << std::endl;
    }

    // 输入维度：NHWC -> [1, H, W, C]；NCHW -> [1, C, H, W]。
    if (in_attrs_[0].fmt == RKNN_TENSOR_NCHW) {
        model_ch_ = in_attrs_[0].dims[1];
        model_h_ = in_attrs_[0].dims[2];
        model_w_ = in_attrs_[0].dims[3];
    } else {
        model_h_ = in_attrs_[0].dims[1];
        model_w_ = in_attrs_[0].dims[2];
        model_ch_ = in_attrs_[0].dims[3];
    }

    // 阶段 4：分配一帧模型输入所需的连续 RGB888 缓冲。
    num_outputs_ = static_cast<int>(io_num_.n_output);
    input_size_ = static_cast<size_t>(model_w_) * model_h_ * model_ch_;
    rgb_buf_ = new uint8_t[input_size_];

    // 后处理高频访问量化参数，将其缓存为简单 vector，避免反复读取 attr。
    for (uint32_t i = 0; i < io_num_.n_output; ++i) {
        out_scales_.push_back(out_attrs_[i].scale);
        out_zps_.push_back(out_attrs_[i].zp);
    }
    outputs_.resize(io_num_.n_output);

    // 阶段 5：配置 RGA 源/目标几何信息；真正的硬件转换在每帧 detect() 中发生。
    if (!resizer_.init(src_w, src_h, src_stride, model_w_, model_h_)) {
        release();
        return false;
    }

    load_labels(label_path);

    std::cout << "[yolo] model loaded: input " << model_w_ << "x" << model_h_
              << "x" << model_ch_ << ", outputs " << io_num_.n_output;
    if (num_outputs_ == 3) {
        std::cout << " (yolov5 3-head)";
    } else if (num_outputs_ == 9) {
        std::cout << " (yolov8 9-output DFL)";
    } else if (num_outputs_ == 1) {
        std::cout << " (yolov8 1-output fused)";
    }
    std::cout << std::endl;
    return true;
}

bool RknnYolo::detect(int src_fd, std::vector<Detection> &out) {
    // detect() 是同步的一帧事务：返回时输出已后处理完，RKNN 输出句柄也已释放。
    out.clear();
    if (ctx_ == 0 || src_fd < 0) {
        return false;
    }

    // 1) RGA：NV12 -> RGB888（模型输入尺寸）
    if (!resizer_.nv12_to_rgb888(src_fd, rgb_buf_)) {
        return false;
    }

    // 2) 设置输入。pass_through=0 表示允许 Runtime 按模型要求处理输入类型/布局；
    // 当前缓冲实际为模型尺寸的 NHWC UINT8 RGB888。
    rknn_input inputs[1];
    std::memset(inputs, 0, sizeof(inputs));
    inputs[0].index = 0;
    inputs[0].type = RKNN_TENSOR_UINT8;
    inputs[0].size = input_size_;
    inputs[0].fmt = RKNN_TENSOR_NHWC;
    inputs[0].pass_through = 0;
    inputs[0].buf = rgb_buf_;

    if (rknn_inputs_set(ctx_, io_num_.n_input, inputs) < 0) {
        std::cerr << "[yolo] rknn_inputs_set failed" << std::endl;
        return false;
    }

    // 3) 在 RK3588 NPU 上执行模型。该调用完成后才可获取本次输出。
    if (rknn_run(ctx_, nullptr) < 0) {
        std::cerr << "[yolo] rknn_run failed" << std::endl;
        return false;
    }

    // 4) 取输出。want_float=1 会让 Runtime 返回 float，使用方便但增加转换开销；
    // 量化多头模型保持 int8，后处理用每个张量独立的 scale/zp 手动反量化。
    std::memset(outputs_.data(), 0, sizeof(rknn_output) * outputs_.size());
    for (size_t i = 0; i < outputs_.size(); ++i) {
        outputs_[i].want_float = (num_outputs_ == 1) ? 1 : 0;
        outputs_[i].index = static_cast<uint32_t>(i);
    }
    if (rknn_outputs_get(ctx_, io_num_.n_output, outputs_.data(), nullptr) < 0) {
        std::cerr << "[yolo] rknn_outputs_get failed" << std::endl;
        return false;
    }

    // 5) 按输出个数分派。模型导出头与后处理必须完全匹配，否则框坐标和置信度无意义。
    bool ok = false;
    if (num_outputs_ == 3) {
        ok = postprocess_yolov5(out);
    } else if (num_outputs_ == 9) {
        ok = postprocess_yolov8_dfl(out);
    } else {
        ok = postprocess_yolov8(out);
    }

    // outputs_get() 得到的 buffer 由 Runtime 管理，每帧必须 release，不能跨帧长期保存指针。
    rknn_outputs_release(ctx_, io_num_.n_output, outputs_.data());
    return ok;
}

bool RknnYolo::postprocess_yolov5(std::vector<Detection> &out) {
    // 三个 feature map 对应 stride 8/16/32；每个网格有 3 个预定义 anchor。
    const int strides[3] = {8, 16, 32};
    const int anchors[3][6] = {
        {10, 13, 16, 30, 33, 23},
        {30, 61, 62, 45, 59, 119},
        {116, 90, 156, 198, 373, 326},
    };

    std::vector<Detection> cands;
    for (int h = 0; h < 3; ++h) {
        int8_t *input = static_cast<int8_t *>(outputs_[h].buf);
        float scale = out_scales_[h];
        int32_t zp = out_zps_[h];

        int grid_h = model_h_ / strides[h];
        int grid_w = model_w_ / strides[h];
        int grid_len = grid_h * grid_w;

        for (int a = 0; a < 3; ++a) {
            for (int i = 0; i < grid_h; ++i) {
                for (int j = 0; j < grid_w; ++j) {
                    // NCHW 通道优先布局：每个 anchor 占 85 通道（xywh + obj + 80 类）。
                    int off = (85 * a) * grid_len + i * grid_w + j;
                    int8_t *p = input + off;

                    // YOLOv5 最终 score = objectness × 最大类别概率。
                    float obj_conf = deqnt_affine(p[4 * grid_len], zp, scale);
                    if (obj_conf < kConfThreshold) continue;

                    float max_prob = -1.f;
                    int max_cls = 0;
                    for (int k = 0; k < kCocoClassNum; ++k) {
                        float prob = deqnt_affine(p[(5 + k) * grid_len], zp, scale);
                        if (prob > max_prob) {
                            max_prob = prob;
                            max_cls = k;
                        }
                    }
                    float score = obj_conf * max_prob;
                    if (score < kConfThreshold) continue;

                    // 按 YOLOv5 导出头公式从网格偏移和 anchor 还原中心点及宽高。
                    float bx = (deqnt_affine(p[0], zp, scale) * 2.f - 0.5f + j) * strides[h];
                    float by = (deqnt_affine(p[grid_len], zp, scale) * 2.f - 0.5f + i) * strides[h];
                    float bw = std::pow(deqnt_affine(p[2 * grid_len], zp, scale) * 2.f, 2) *
                               anchors[h][a * 2];
                    float bh = std::pow(deqnt_affine(p[3 * grid_len], zp, scale) * 2.f, 2) *
                               anchors[h][a * 2 + 1];

                    Detection d;
                    d.xmin = bx - bw / 2.f;
                    d.ymin = by - bh / 2.f;
                    d.xmax = bx + bw / 2.f;
                    d.ymax = by + bh / 2.f;
                    d.score = score;
                    d.class_id = max_cls;
                    cands.push_back(d);
                }
            }
        }
    }

    nms(cands, out, kNmsThreshold);

    // 把模型坐标缩放回采集帧坐标，并裁剪到画面内。
    float sx = static_cast<float>(src_w_) / model_w_;
    float sy = static_cast<float>(src_h_) / model_h_;
    for (auto &d : out) {
        d.xmin = std::max(0.f, d.xmin * sx);
        d.ymin = std::max(0.f, d.ymin * sy);
        d.xmax = std::min(static_cast<float>(src_w_), d.xmax * sx);
        d.ymax = std::min(static_cast<float>(src_h_), d.ymax * sy);
    }
    return true;
}

bool RknnYolo::postprocess_yolov8(std::vector<Detection> &out) {
    // yolov8 输出：[1, 84, 8400]，84 = 4(xywh) + 80(classes)，通道优先布局。
    float *feat = static_cast<float *>(outputs_[0].buf);
    int prop = 4 + kCocoClassNum;
    // 输出元素总数 = prop * anchors，从 tensor 尺寸反推 anchors 个数。
    int n = static_cast<int>(outputs_[0].size) / sizeof(float) / prop;

    std::vector<Detection> cands;
    for (int i = 0; i < n; ++i) {
        // 通道优先布局：[cx 全部候选][cy 全部候选][w][h][class0]...[class79]。
        float cx = feat[0 * n + i];
        float cy = feat[1 * n + i];
        float w = feat[2 * n + i];
        float h = feat[3 * n + i];

        float max_score = -1.f;
        int max_cls = 0;
        for (int k = 0; k < kCocoClassNum; ++k) {
            float s = feat[(4 + k) * n + i];
            if (s > max_score) {
                max_score = s;
                max_cls = k;
            }
        }
        if (max_score < kConfThreshold) continue;

        Detection d;
        d.xmin = cx - w / 2.f;
        d.ymin = cy - h / 2.f;
        d.xmax = cx + w / 2.f;
        d.ymax = cy + h / 2.f;
        d.score = max_score;
        d.class_id = max_cls;
        cands.push_back(d);
    }

    nms(cands, out, kNmsThreshold);

    float sx = static_cast<float>(src_w_) / model_w_;
    float sy = static_cast<float>(src_h_) / model_h_;
    for (auto &d : out) {
        d.xmin = std::max(0.f, d.xmin * sx);
        d.ymin = std::max(0.f, d.ymin * sy);
        d.xmax = std::min(static_cast<float>(src_w_), d.xmax * sx);
        d.ymax = std::min(static_cast<float>(src_h_), d.ymax * sy);
    }
    return true;
}

bool RknnYolo::postprocess_yolov8_dfl(std::vector<Detection> &out) {
    // yolov8 9 输出（airockchip 未融合头，DFL 分布）：
    //   每个尺度 3 个输出：reg[1,64,h,w]（4 边 × 16 bin DFL）、
    //                     cls[1,80,h,w]（类别，已在模型内 sigmoid）、
    //                     score_sum[1,1,h,w]（快速过滤辅助输出）。
    const int strides[3] = {8, 16, 32};
    const int dfl_len = 16;

    std::vector<Detection> cands;
    // 每个尺度连续占 outputs_ 中 3 项：索引 s*3+0/1/2。
    for (int s = 0; s < 3; ++s) {
        int stride = strides[s];
        int grid_h = model_h_ / stride;
        int grid_w = model_w_ / stride;
        int grid_len = grid_h * grid_w;

        // reg 64 通道 = 4 条边 * 16 个 DFL bin；cls 为 80 类；sum 是快速过滤辅助头。
        int8_t *box_tensor = static_cast<int8_t *>(outputs_[s * 3 + 0].buf);
        int8_t *score_tensor = static_cast<int8_t *>(outputs_[s * 3 + 1].buf);
        int8_t *sum_tensor = static_cast<int8_t *>(outputs_[s * 3 + 2].buf);

        float box_scale = out_scales_[s * 3 + 0];
        int32_t box_zp = out_zps_[s * 3 + 0];
        float score_scale = out_scales_[s * 3 + 1];
        int32_t score_zp = out_zps_[s * 3 + 1];
        float sum_scale = out_scales_[s * 3 + 2];
        int32_t sum_zp = out_zps_[s * 3 + 2];

        for (int i = 0; i < grid_h; ++i) {
            for (int j = 0; j < grid_w; ++j) {
                // 三个张量均为 NCHW；offset 指向某一通道内网格 (i,j) 的元素。
                int offset = i * grid_w + j;

                // 快速过滤：score_sum 低于阈值说明该 anchor 无目标。
                float score_sum = deqnt_affine(sum_tensor[offset], sum_zp, sum_scale);
                if (score_sum < kConfThreshold) continue;

                // 最大类别分数（已 sigmoid）。
                float max_score = 0.f;
                int max_cls = 0;
                for (int c = 0; c < kCocoClassNum; ++c) {
                    float sc = deqnt_affine(score_tensor[c * grid_len + offset],
                                            score_zp, score_scale);
                    if (sc > max_score) {
                        max_score = sc;
                        max_cls = c;
                    }
                }
                if (max_score < kConfThreshold) continue;

                // DFL 解码：4 边 × 16 bin，通道优先（第 k 通道 stride = grid_len）。
                float before_dfl[64];
                for (int k = 0; k < 64; ++k) {
                    before_dfl[k] = deqnt_affine(box_tensor[k * grid_len + offset],
                                                 box_zp, box_scale);
                }
                float box4[4];
                compute_dfl(before_dfl, dfl_len, box4);

                // 网格中心是 (j+0.5, i+0.5)，DFL 给出中心到左/上/右/下的距离。
                float x1 = (-box4[0] + j + 0.5f) * stride;
                float y1 = (-box4[1] + i + 0.5f) * stride;
                float x2 = (box4[2] + j + 0.5f) * stride;
                float y2 = (box4[3] + i + 0.5f) * stride;

                Detection d;
                d.xmin = x1;
                d.ymin = y1;
                d.xmax = x2;
                d.ymax = y2;
                d.score = max_score;
                d.class_id = max_cls;
                cands.push_back(d);
            }
        }
    }

    nms(cands, out, kNmsThreshold);

    // 本项目预处理直接拉伸到模型尺寸，没有 letterbox padding，所以 x/y 可独立线性缩放。
    float sx = static_cast<float>(src_w_) / model_w_;
    float sy = static_cast<float>(src_h_) / model_h_;
    for (auto &d : out) {
        d.xmin = std::max(0.f, d.xmin * sx);
        d.ymin = std::max(0.f, d.ymin * sy);
        d.xmax = std::min(static_cast<float>(src_w_), d.xmax * sx);
        d.ymax = std::min(static_cast<float>(src_h_), d.ymax * sy);
    }
    return true;
}

void RknnYolo::release() {
    // 先销毁 Runtime context，再释放由本类 new[] 的元数据和输入缓冲。
    if (ctx_ != 0) {
        rknn_destroy(ctx_);
        ctx_ = 0;
    }
    delete[] in_attrs_;
    in_attrs_ = nullptr;
    delete[] out_attrs_;
    out_attrs_ = nullptr;
    delete[] rgb_buf_;
    rgb_buf_ = nullptr;
}

}  // namespace ros_rknn
