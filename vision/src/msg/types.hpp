// 跨层消息使用的基础类型：不依赖 OpenCV / ROS / pthread，
// 保证状态机与总线纯逻辑可以在本机 g++ 直接单测。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace trackmsg {

// 稳态时钟时间戳（纳秒），由生产侧统一填 std::chrono::steady_clock。
using TsNs = std::int64_t;

struct Point2I {
    int x = 0;
    int y = 0;
};

// 黄线检测结果（由 yellow_line::Result + YellowStopDetector 状态映射而来）
struct YellowInfo {
    bool valid = false;
    int area = 0;
    int box[4] = {0, 0, 0, 0};   // x, y, w, h（原图坐标）
    double confidence = 0.0;     // 低通滤波后置信度 0..1
    int phase = 0;               // 0=IDLE 1=ARMED 2=STOPPED
    bool stop_request = false;   // 本帧请求停车的一次性边沿（原 YellowStopDetector::update 返回值）
    bool stop_cycle_done = false; // 停车周期结束标志（检测器触发即复位，不再等 0x12）
};

// 锥桶检测占位：本轮没有检测器，valid 恒为 false，字段先固定以便后续扩展。
struct ConeInfo {
    bool valid = false;
    int box[4] = {0, 0, 0, 0};
    int area = 0;
};

// 逐段耗时（毫秒），与现 FrameTiming / /state.ms 字段一致
struct TimingMs {
    double mask = 0.0;
    double center = 0.0;
    double ipm = 0.0;
    double yel = 0.0;
    double draw = 0.0;
    double enc = 0.0;
    double mask_colour = 0.0;
    double mask_otsu = 0.0;
    double mask_cc = 0.0;
    double mask_hole = 0.0;
};

// 感知层产物：字段与现 gcs::FrameSnapshot / /state JSON 一一对应，保证上位机口径不变。
// 只含纯数据类型，不依赖 OpenCV，供规划层直接消费。
struct PerceptionMsg {
    std::uint64_t seq = 0;
    TsNs ts_ns = 0;
    int width = 320;
    int height = 240;
    int roi_top_eff = 0;
    double fps = 0.0;

    bool near_valid = false;
    bool far_valid = false;
    int near_x = 0, near_y = 0, near_offset_px = 0;
    int far_x = 0, far_y = 0, far_offset_px = 0;

    std::vector<Point2I> center;
    std::vector<Point2I> left;
    std::vector<Point2I> right;

    YellowInfo yellow;
    ConeInfo cone;

    int otsu = 0;
    int vmin_eff = 0;
    int near_gray = -1;
    int band_count = 0;
    int band_actual[6] = {-1, -1, -1, -1, -1, -1};

    TimingMs timing;
};

// 下位机遥测（serial_bridge 解析 0x10/0x11/0x12 后经 ROS 适配器填入）
struct TelemetryMsg {
    bool link = false;           // 心跳/握手链路是否正常
    double yaw = 0.0;            // 度
    double gyro_z = 0.0;         // 度/s
    double speed = 0.0;          // 归一化速度 ±100
    std::int32_t pulse_l = 0;
    std::int32_t pulse_r = 0;
    double steer = 0.0;          // 最近一次下发转向
    int stops = 0;               // 停车完成计数
    int frame_age_ms = -1;       // 距下位机最后一帧毫秒数
    TsNs ts_ns = 0;
};

// 雷达最近一圈（lidar::Frame 的纯数据映射，去掉 OpenCV 无关依赖）
struct LidarPoint {
    float angle_deg = 0.0f;
    int dist_mm = 0;
};

struct LidarMsg {
    std::uint64_t seq = 0;
    bool connected = false;
    double fps = 0.0;
    double hz = 0.0;
    int baud = 0;
    std::string mode;
    std::string device;
    std::string err;
    std::vector<LidarPoint> points;
    TsNs ts_ns = 0;
};

// 融合层输出：只做时间对齐、有效性标注和最简前方障碍标注，不引入 EKF。
struct FusionMsg {
    bool link = false;
    int link_age_ms = -1;
    double yaw = 0.0;
    double gyro_z = 0.0;
    double speed = 0.0;
    std::int32_t pulse_l = 0;
    std::int32_t pulse_r = 0;
    bool lidar_connected = false;
    int front_obstacle_mm = -1;  // 正前方 ±15° 最近障碍，-1=无
    TsNs ts_ns = 0;
};

// 决策规划层输出：保持像素偏差口径，转向增益仍由 serial_bridge 计算（行为不变）。
struct PlanMsg {
    std::uint64_t frame_seq = 0;
    bool near_valid = false;
    bool far_valid = false;
    int near_offset_px = 0;
    int far_offset_px = 0;
    int state = 0;               // VehicleState 枚举值
    int state_reason = 0;        // 最近一次转移原因码
    bool fault_stop = false;     // 心跳超时等故障请求安全停车（一次性边沿）
    TsNs ts_ns = 0;
};

// 控制层命令枚举：与串口协议命令字解耦，由 ROS IO 适配器映射到现有话题。
enum class VehicleCmdType {
    Handshake,
    Stop,
    Start,
    TurnLeft,
    TurnRight,
};

struct VehicleCommand {
    VehicleCmdType type = VehicleCmdType::Handshake;
    std::uint64_t seq = 0;
    TsNs ts_ns = 0;
};

}  // namespace trackmsg
