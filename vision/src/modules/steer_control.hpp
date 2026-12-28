// 控制层（纯逻辑，不依赖 OpenCV/ROS，可本机单测）：
//   只保留两个偏差点 —— 近端点、远端前视点。偏差不再用像素，而是"方位角"：
//   取点相对画幅底边中点（锚点，车头正前方）的有符号夹角，单位度，右为正。
//
//       总偏差 = far_gain × 远端方位角 + near_gain × 近端方位角   → clamp ±100
//
// 为什么用角度：
//   · 角度是对的几何量。像素偏差要靠车道宽/半宽归一化，路宽一变或单侧布线一错，
//     增益就跟着错；方位角只跟"点在哪个方向"有关，与车道宽、IPM 尺度无关。
//   · 不需要死区/权重/限幅：像素律里"限幅前视 − 近端"这类差分量在恒曲率弯里两项
//     几乎相等，权重会掉到 0，急弯反而没力；角度律的两项随弯度单调增大。
//   · 两点必须互补：远端给"该往哪打"（含横向偏移与前方曲率），近端给"车身此刻偏了多少"。
//
// 2026-11-22：原两条律（law 0 = 近馈 + 限幅前视差 + 曲率前馈；law 1 = 拟合半径形状函数）
// 连同 path_fit.hpp、normalize_offset_px、quadratic_coeff、SteerParams/SteerInputs、
// FitSteerParams/FitSteerInputs 整条删除，只留这条角度律。
#pragma once

#include <algorithm>
#include <cmath>

#include "msg/types.hpp"

namespace trackmsg {

// 远端前视点至少要比近端点远这么多行：两点太近时远端项只是把近端项按比例放大，
// 又一个"同一个量算两遍"的坑，所以近到该值以下就直接不用远端项。
constexpr int kMinFarSpanRows = 4;

struct AngleSteerParams {
    double far_gain = 1.0;    // 远端方位角系数（分/度）
    double near_gain = 0.45;  // 近端方位角系数 K（分/度）
    double far_max_delta = 2.0;  // 远端方位角单帧最大跳变（°/帧），0=不限
};

struct AngleSteerInputs {
    bool near_valid = false;
    int near_x = 0;
    int near_y = 230;
    bool far_valid = false;
    int far_x = 0;
    int far_y = 185;
    int anchor_x = 160;    // 方位角原点：画幅底边中点（320x240 时就是 160,239）
    int anchor_y = 239;
};

// 本帧两个偏差点各自的角度与贡献（纯输出，不参与运算）。
// /state 的 "ctrl" 块与 8081 HUD 只显示这里的东西：两个角多少度、各出了多少力、
// 总和有没有打满。看得见分项，才分得清"打满是因为远端还是近端"。
struct SteerTerms {
    bool near_valid = false;
    double near_deg = 0.0;     // 近端方位角（度，右正）
    double near_term = 0.0;    // 近端贡献 = near_gain × near_deg
    bool far_valid = false;
    double far_deg = 0.0;      // 远端方位角（度，右正）
    double far_term = 0.0;     // 远端贡献 = far_gain × far_deg
    double command = 0.0;      // 最终输出 ±100
    int sat = 0;               // 是否打满（|command| ≥ 99.5）
};

// 点 (x,y) 相对锚点的方位角（度）：0 = 锚点正上方，右侧为正。
// 点落在锚点所在行或更靠下时夹角没有意义（dy ≤ 0），返回 0。
inline double bearing_deg(int x, int y, int anchor_x, int anchor_y)
{
    const int dy = anchor_y - y;
    if (dy <= 0) return 0.0;
    static const double kRadToDeg = 57.29577951308232;
    return std::atan2(static_cast<double>(x - anchor_x), static_cast<double>(dy)) * kRadToDeg;
}

// 动态前视行：越远行号越小。车速越快看得越远，但不越过 y_far_limit，也不贴近近端。
inline int dynamic_lookahead_row(int y_near, int y_far_limit, int roi_top,
                                 double speed, double base, double per_speed)
{
    const double look = base + per_speed * std::fabs(speed);
    const int y = y_near - static_cast<int>(std::lround(look));
    const int y_floor = std::max(y_far_limit, roi_top + 8);
    const int y_ceil = y_near - 5;
    if (y_floor > y_ceil) return y_ceil;
    return std::clamp(y, y_floor, y_ceil);
}

// 汇总输出 ±100 转向量。terms 只用于显示（传 nullptr 时零开销）。
// 近端点无效 → 回中（0）：连车头附近的路在哪都不知道，任何角度都是猜的。
inline double compute_steer_angle(const AngleSteerInputs& in, const AngleSteerParams& params,
                                  SteerTerms* terms = nullptr)
{
    if (terms != nullptr) *terms = SteerTerms{};
    if (!in.near_valid) return 0.0;

    static double s_far_filtered = 0.0;      // 上一帧过滤后的 far_deg
    static double s_far_last_delta = 0.0;    // 上一帧的 Δ（判断是否反向跳变）

    const double near_deg = bearing_deg(in.near_x, in.near_y, in.anchor_x, in.anchor_y);
    const double near_term = params.near_gain * near_deg;
    double command = near_term;
    if (terms != nullptr) {
        terms->near_valid = true;
        terms->near_deg = near_deg;
        terms->near_term = near_term;
    }

    if (in.far_valid && in.far_y <= in.near_y - kMinFarSpanRows) {
        const double raw = bearing_deg(in.far_x, in.far_y, in.anchor_x, in.anchor_y);
        if (params.far_max_delta > 0.0) {
            // 只限"反向跳变"（本帧 Δ 与上帧 Δ 异号），同向渐变（入弯出弯）完全放行。
            // 直道抖是反复跳变 → 被压住；急弯是单调爬 → 零滞后。
            const double delta = raw - s_far_filtered;
            const bool reverse = (delta > 0.0 && s_far_last_delta < 0.0) ||
                                 (delta < 0.0 && s_far_last_delta > 0.0);
            if (reverse) {
                s_far_filtered += std::clamp(delta, -params.far_max_delta, params.far_max_delta);
            } else {
                s_far_filtered = raw;
            }
            s_far_last_delta = delta;
        } else {
            s_far_filtered = raw;
        }
        const double far_deg = s_far_filtered;
        const double far_term = params.far_gain * far_deg;
        command += far_term;
        if (terms != nullptr) {
            terms->far_valid = true;
            terms->far_deg = far_deg;
            terms->far_term = far_term;
        }
    } else {
        // far 无效时复位滤波状态，避免下一次 far 有效时从旧值跳
        s_far_filtered = 0.0;
        s_far_last_delta = 0.0;
    }

    const double final_command = std::clamp(command, -100.0, 100.0);
    if (terms != nullptr) {
        // 去掉 -0.0：角度为负零时 "%.1f" 会打成 "-0.0"，看着像出了力
        if (std::fabs(terms->near_term) < 1e-12) terms->near_term = 0.0;
        if (std::fabs(terms->far_term) < 1e-12) terms->far_term = 0.0;
        terms->command = final_command;
        terms->sat = std::fabs(final_command) >= 99.5 ? 1 : 0;
    }
    return final_command;
}

}  // namespace trackmsg
