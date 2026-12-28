#pragma once
// start_odometer.hpp — 「起点里程」：从开始（速度达标点）累计的左右轮平均脉冲
//
// 背景（2026-11-29 现场定）：
//   最终停车（0x03，赛道到头）除了视觉到头条件，还要满足**从开始累计到 ~70000 脉冲**
//   才允许触发 —— 全程里程约 70000，到终点区之前一律不停，防止起步/半途掩码误判
//   （岔道/环岛口路面短暂断开）把车"最终停车"停死在半路（0x03 是锁死的，只能重启）。
//
// 「开始」与环岛状态机（modules/roundabout.hpp）严格同一口径：
//   |speed| >= start_speed 连续 start_frames 帧时锁存左右轮脉冲基线（速度达标点），
//   之后每帧输出 0.5*(ΔL + ΔR)（下位机上电累计脉冲的增量）。
//
// 重新武装：
//   · 发车（0x07）命令：主循环收到 gcs::start_command_seq 变化时 reset()，下一次速度达标
//     重新锁基线（新的一圈从新起点算）；
//   · 下位机重新上电：脉冲明显回退（> kResetDropPulses）时自动 reset()，重新等速度达标。
//   注意：reset() 之后"未开始"阶段输出 0，门控保持关闭（最终停车不会在发车/上电瞬间误触发）。
//
// 纯头文件、无 OpenCV/ROS 依赖，本机 g++ 可直接单测（tests/test_start_odometer.cpp）。
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace trackmsg {

// 下位机脉冲是无符号累计值（int32 回绕安全）：差值按 uint32 做再转回 int32。
inline double start_odom_pulse_delta(std::int32_t now, std::int32_t base)
{
    return static_cast<double>(static_cast<std::int32_t>(
        static_cast<std::uint32_t>(now) - static_cast<std::uint32_t>(base)));
}

// 脉冲一次回退超过这么多就认为下位机重新上电（一次发车最多倒车几十脉冲，
// 手动推车也不会超过这个量级；阈值只用于识别"计数清零重来"）。
inline constexpr double kStartOdomResetDropPulses = 1000.0;

class StartOdometer {
  public:
    // 每帧调一次；返回从起点基线累计的左右轮平均脉冲（还没开始 = 0）。
    // speed：下位机 ±100 归一化实际速度；pulse_l/pulse_r：下位机上电累计脉冲。
    double update(double speed, std::int32_t pulse_l, std::int32_t pulse_r,
                  double start_speed, int start_frames)
    {
        // 下位机重新上电：脉冲回退（计数清零）→ 当新一圈，重新等速度达标
        if (seen_ && (start_odom_pulse_delta(pulse_l, last_l_) < -kStartOdomResetDropPulses ||
                      start_odom_pulse_delta(pulse_r, last_r_) < -kStartOdomResetDropPulses)) {
            reset();
        }
        last_l_ = pulse_l;
        last_r_ = pulse_r;
        seen_ = true;

        if (!latched_) {
            if (std::fabs(speed) >= start_speed) {
                ++start_frames_;
            } else {
                start_frames_ = 0;
            }
            if (start_frames_ >= std::max(1, start_frames)) {
                latched_ = true;
                base_l_ = pulse_l;
                base_r_ = pulse_r;
            }
        }
        pulses_ = latched_
            ? 0.5 * (start_odom_pulse_delta(pulse_l, base_l_) +
                     start_odom_pulse_delta(pulse_r, base_r_))
            : 0.0;
        return pulses_;
    }

    // 重新等"开始"（发车命令 / 下位机重新上电 / 改调试参数时手动调用）
    void reset()
    {
        latched_ = false;
        seen_ = false;
        start_frames_ = 0;
        base_l_ = base_r_ = 0;
        last_l_ = last_r_ = 0;
        pulses_ = 0.0;
    }

    // ---- 只读 ----
    bool latched() const { return latched_; }        // 起点基线是否已锁存（=已经"开始"）
    double pulses() const { return pulses_; }        // 从起点累计的左右轮平均脉冲
    int start_frames() const { return start_frames_; }   // 速度达标已连续帧数（调试用）
    std::int32_t base_l() const { return base_l_; }
    std::int32_t base_r() const { return base_r_; }

  private:
    bool latched_ = false;       // 已锁存起点基线
    bool seen_ = false;          // 是否已有上一帧原始脉冲（回退检测用）
    int start_frames_ = 0;       // 速度达标连续帧数
    std::int32_t base_l_ = 0;    // 起点基线（速度达标点的左右轮累计脉冲）
    std::int32_t base_r_ = 0;
    std::int32_t last_l_ = 0;    // 上一帧原始脉冲（回退检测用）
    std::int32_t last_r_ = 0;
    double pulses_ = 0.0;        // 最近一次 update 的起点里程
};

}   // namespace trackmsg
