/**
 * @file imu_node.h
 * @brief ImuNode 声明：用 ROS2 Timer 读取 SH3001，并发布标准 sensor_msgs/Imu。
 *
 * 发布 Topic：imu/data；Timer 周期：10 ms（100 Hz 尝试频率）。
 */
#ifndef ROS_RKNN_IMU_NODE_H
#define ROS_RKNN_IMU_NODE_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "ros_rknn/imu_sh3001.h"

namespace ros_rknn {

class ImuNode : public rclcpp::Node {
public:
    explicit ImuNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    // 打开 IMU 设备。返回 false 表示找不到 sh3001。
    bool init();

private:
    // Timer 到期后由 Executor 调用；读取是非阻塞的，没有新事件时保留上次采样。
    void timer_callback();

    ImuSh3001 imu_;
    ImuSample sample_;
    // SharedPtr 由 rclcpp 管理底层 DDS/Timer 资源生命周期。
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ros_rknn

#endif  // ROS_RKNN_IMU_NODE_H
