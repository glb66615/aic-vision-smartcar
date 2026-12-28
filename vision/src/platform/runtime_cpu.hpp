// 线程绑核（Orange Pi Zero 2W / Allwinner H618，4×Cortex-A53）
//
// 分工（上位机 /state 之外的"隐形"资源分配）：
//   core 0  系统中断 + ROS2（launch、serial_bridge、以后的数据融合）
//   core 1  摄像头采集 + 道路识别（capture_cv 主线程）
//   core 2  MJPEG 编码（以后语义识别的模型推理也放这个核）
//   core 3  激光雷达解析 + 控制口 HTTP
//
// 注意：pthread 的亲和性是"每线程"的，所以每个线程启动时各自调用一次。
#pragma once

#include <pthread.h>
#include <sched.h>
#include <thread>

namespace runtime {

constexpr int kOs = 0;       // 系统 + ROS2 通信
constexpr int kVision = 1;   // 图像采集 + 识别
constexpr int kEncode = 2;   // MJPEG 编码（预留语义识别）
constexpr int kLidar = 3;    // 激光雷达 + 控制口

inline bool pin_current_thread(int core)
{
    if (core < 0) return false;
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(core, &set);
    return pthread_setaffinity_np(pthread_self(), sizeof(set), &set) == 0;
}

// 读当前线程实际生效的核（拿不到返回 -1），用来验证绑核有没有成功
inline int current_core()
{
    cpu_set_t set;
    if (pthread_getaffinity_np(pthread_self(), sizeof(set), &set) != 0) return -1;
    for (int i = 0; i < CPU_SETSIZE; ++i) {
        if (CPU_ISSET(i, &set)) return i;
    }
    return -1;
}

}  // namespace runtime
