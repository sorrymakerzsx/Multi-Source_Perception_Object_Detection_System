/**
 * @file imu_sh3001.cpp
 * @brief 扫描 Linux input 设备并非阻塞读取 SH3001 六轴原始事件。
 *
 * SH3001 内核驱动将加速度计和陀螺仪注册成两个 event 设备；本类按设备名而不是固定 eventN
 * 查找，避免 event 编号随启动顺序变化。
 */
#include "ros_rknn/imu_sh3001.h"

#include <dirent.h>
#include <fcntl.h>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cstring>
#include <iostream>
#include <string>

namespace ros_rknn {

namespace {

// 打开名字包含 name 的第一个 input 设备。
int open_input_by_name(const char *name) {
    DIR *dir = opendir("/dev/input");
    if (!dir) {
        return -1;
    }
    int found = -1;
    struct dirent *ent;
    while ((ent = readdir(dir)) != nullptr) {
        std::string fn = ent->d_name;
        if (fn.rfind("event", 0) != 0) {
            continue;
        }
        std::string path = std::string("/dev/input/") + fn;
        int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK);
        if (fd < 0) {
            continue;
        }
        // EVIOCGNAME 向 input 子系统查询真实设备名；匹配成功后把 fd 留给调用者管理。
        char devname[256] = {0};
        if (ioctl(fd, EVIOCGNAME(sizeof(devname) - 1), devname) >= 0 &&
            std::strstr(devname, name) != nullptr) {
            found = fd;
            break;
        }
        close(fd);
    }
    closedir(dir);
    return found;
}

}  // namespace

bool ImuSh3001::open() {
    // 板卡实际 input 设备名（不同内核可能不同），按顺序尝试。
    static const char *accel_names[] = {"sh3001_acc", "gsensor"};
    static const char *gyro_names[] = {"sh3001_gyro", "gyro"};

    for (const char *n : accel_names) {
        accel_fd_ = open_input_by_name(n);
        if (accel_fd_ >= 0) break;
    }
    for (const char *n : gyro_names) {
        gyro_fd_ = open_input_by_name(n);
        if (gyro_fd_ >= 0) break;
    }

    if (accel_fd_ < 0 && gyro_fd_ < 0) {
        std::cerr << "[imu] no sh3001 input device found (checked /dev/input/event*)" << std::endl;
        return false;
    }
    std::cout << "[imu] accel fd=" << accel_fd_ << ", gyro fd=" << gyro_fd_ << std::endl;
    return true;
}

bool ImuSh3001::read(ImuSample &sample) {
    // 两个 fd 均为 O_NONBLOCK。while 会一次排空内核中已积累的事件，遇到 EAGAIN 即结束。
    bool any = false;
    struct input_event ev;
    int fds[2] = {accel_fd_, gyro_fd_};
    bool is_accel[2] = {true, false};

    for (int i = 0; i < 2; ++i) {
        int fd = fds[i];
        if (fd < 0) {
            continue;
        }
        ssize_t n;
        while ((n = ::read(fd, &ev, sizeof(ev))) == static_cast<ssize_t>(sizeof(ev))) {
            any = true;
            // EV_SYN 只表示一组轴事件结束；本项目保存各轴最新值，因此只处理 EV_ABS。
            if (ev.type != EV_ABS) {
                continue;
            }
            int32_t v = ev.value;
            if (is_accel[i]) {
                switch (ev.code) {
                    case ABS_X: sample.accel_x = v; break;
                    case ABS_Y: sample.accel_y = v; break;
                    case ABS_Z: sample.accel_z = v; break;
                    default: break;
                }
            } else {
                switch (ev.code) {
                    case ABS_RX: sample.gyro_x = v; break;
                    case ABS_RY: sample.gyro_y = v; break;
                    case ABS_RZ: sample.gyro_z = v; break;
                    default: break;
                }
            }
        }
    }
    return any;
}

void ImuSh3001::release() {
    // accel/gyro 可单独存在，所以分别判断和关闭。
    if (accel_fd_ >= 0) {
        close(accel_fd_);
        accel_fd_ = -1;
    }
    if (gyro_fd_ >= 0) {
        close(gyro_fd_);
        gyro_fd_ = -1;
    }
}

}  // namespace ros_rknn
