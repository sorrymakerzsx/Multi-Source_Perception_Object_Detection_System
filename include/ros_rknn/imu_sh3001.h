/**
 * @file imu_sh3001.h
 * @brief SH3001 六轴 IMU 的 Linux input 用户态读取封装。
 *
 * 内核驱动把 sh3001 暴露成两个 input 设备：
 *   - "sh3001_acc"：加速度计，EV_ABS 上报 ABS_X/ABS_Y/ABS_Z；
 *   - "sh3001_gyro"：陀螺仪，  EV_ABS 上报 ABS_RX/ABS_RY/ABS_RZ。
 * 这里扫描 /dev/input/event*，按设备名匹配并非阻塞读取事件。
 *
 * 注意：上报的是原始 ADC 值（int16 量程内的原始数），换算成 g / dps 需按驱动
 * 配置的量程比例缩放（见 README）。默认输出原始值。
 */
#ifndef ROS_RKNN_IMU_SH3001_H
#define ROS_RKNN_IMU_SH3001_H

#include <cstdint>

namespace ros_rknn {

struct ImuSample {
    // 加速度计原始值（ABS_X/Y/Z）
    int32_t accel_x = 0;
    int32_t accel_y = 0;
    int32_t accel_z = 0;
    // 陀螺仪原始值（ABS_RX/RY/RZ）
    int32_t gyro_x = 0;
    int32_t gyro_y = 0;
    int32_t gyro_z = 0;
};

class ImuSh3001 {
public:
    ImuSh3001() = default;
    ~ImuSh3001() { release(); }

    ImuSh3001(const ImuSh3001 &) = delete;
    ImuSh3001 &operator=(const ImuSh3001 &) = delete;

    // 扫描并打开 accel / gyro 两个 input 设备。返回 false 表示一个都没找到。
    bool open();

    // 非阻塞读取，把新事件合并进 sample。返回是否有任何设备可读。
    bool read(ImuSample &sample);

    // 某一路不存在时，另一条有效通道仍可独立工作。
    bool accel_valid() const { return accel_fd_ >= 0; }
    bool gyro_valid() const { return gyro_fd_ >= 0; }

    void release();

private:
    int accel_fd_ = -1;
    int gyro_fd_ = -1;
};

}  // namespace ros_rknn

#endif  // ROS_RKNN_IMU_SH3001_H
