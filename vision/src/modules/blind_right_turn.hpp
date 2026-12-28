#pragma once
// blind_right_turn.hpp — 盲右弯兜底（T 字右拐、视觉丢线瞬间）
//
// 现场口径（2026-12-01 定稿，用户口述）：
//
//   阶段 1 · 门控解锁（armed）：三个条件同时连续满足
//     ① 地图 = 岔道（roundabout 的 kFork）
//     ② 起点里程 enc ≥ unlock_pulses（默认 30000，和最终停车/转弯分类同一把尺子）
//     ③ 实时航向绝对值 yaw ∈ [yaw_enter_min, yaw_enter_max]（默认 85°~110°）连续 enter_confirm 帧
//   → armed=true（不立刻动作，只是"允许触发"）
//
//   阶段 2 · 触发（blind）：armed 状态下三个条件同时成立
//     ① 左右边线都丢（edges.used_left==0 && edges.used_right==0）连续 lost_frames 帧
//     ② 前馈行人为摆的偏差点 far_point = (frame_cols/2 + offset_px, y_look)
//     ③ far_point 到 mask 上边界（最上白行 y_top）的垂直距离 ≤ top_dist_max（默认 130px）
//   → 记录进入航向 yaw0，blind=true，far_pick 被替换成固定点
//
//   阶段 3 · 退出：blind 中只要 |yaw - yaw0| ≥ exit_delta_deg（默认 75°）
//     → 交回正常控制（blind=false，重新等门控）
//
// 控制律零改动：blind 时只是把 steer_in.far_x / far_y 换成固定点，
// near 仍用真实近端。退出后状态机完全无残留。
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace blindright {

enum class Stage : std::uint8_t {
    kIdle = 0,    // 门控没过
    kArmed = 1,   // 门控过了，等触发
    kBlind = 2,   // 盲右弯控制中
};

struct Params {
    bool enable = true;
    // ---- 门控 ----
    double unlock_pulses = 30000.0;   // 起点里程门槛（脉冲）
    double yaw_enter_min = 85.0;       // 进入 armed 的航向下限（度，绝对值）
    double yaw_enter_max = 110.0;       // 进入 armed 的航向上限
    int enter_confirm = 3;              // 航向连续几帧在窗口内才算 armed
    // ---- 触发 ----
    int lost_frames = 3;                // 左右都丢连续几帧
    double offset_px = 35.0;            // 前馈偏差点横向偏移（右偏，px）
    double top_dist_max = 130.0;        // far_point 到上边界的垂直距离上限（px）
    // ---- 退出 ----
    double exit_delta_deg = 75.0;      // 相对进入航向转过这么多就退出
};

struct Input {
    int map_kind = 0;                  // 0 unknown / 1 circle / 2 fork
    double mileage_pulses = 0.0;       // 起点里程（脉冲）
    double yaw_deg = 0.0;              // 实时航向绝对值（度，带符号；本模块只取 |yaw|）
    bool left_used = false;            // 中线本帧用了左边
    bool right_used = false;           // 中线本帧用了右边
    int top_row = -1;                  // mask 上边界行（最上白行的 y），-1 = 没有
    int feedforward_y = 165;           // 前馈行 y
    int frame_cols = 320;              // 画幅宽（算 far_x 用）
};

struct State {
    Stage stage = Stage::kIdle;
    int enter_run = 0;                 // 航向窗口连续命中帧计数
    int lost_run = 0;                  // 左右都丢连续帧计数
    double yaw0 = 0.0;                 // 进入 blind 时的航向
    int far_x = 0;                     // 当前生效的 far 点（blind 时是固定点）
    int far_y = 0;
    bool far_overridden = false;       // 本帧 far 点是否被盲弯接管
    // 调试 / /state 用
    double top_dist = 0.0;             // far 点到上边界的实际垂直距离
};

inline double wrap_delta(double now, double base)
{
    double d = now - base;
    d = std::fmod(d + 180.0, 360.0);
    if (d < 0.0) d += 360.0;
    return d - 180.0;
}

class Controller {
  public:
    const State& state() const { return st_; }

    void reset() { *this = Controller(); }

    // 每帧调一次。返回本帧 far 点是否被盲弯接管（调用方据此覆盖 steer_in.far_x/far_y）。
    bool update(const Input& in, const Params& p)
    {
        if (!p.enable) {
            st_ = State{};
            return false;
        }

        // ---- blind 中：只看退出（转过 exit_delta_deg 就交回正常） ----
        if (st_.stage == Stage::kBlind) {
            st_.far_x = in.frame_cols / 2 + static_cast<int>(p.offset_px);
            st_.far_y = in.feedforward_y;
            st_.far_overridden = true;
            if (std::fabs(wrap_delta(in.yaw_deg, st_.yaw0)) >= p.exit_delta_deg) {
                st_.stage = Stage::kIdle;
                st_.enter_run = 0;
                st_.lost_run = 0;
                st_.far_overridden = false;
            }
            return st_.far_overridden;
        }

        // ---- 门控 ----
        const bool map_ok = (in.map_kind == 2);   // kFork
        const bool mile_ok = (in.mileage_pulses >= p.unlock_pulses);
        const double ayaw = std::fabs(in.yaw_deg);
        const bool yaw_in = (ayaw >= p.yaw_enter_min && ayaw <= p.yaw_enter_max);

        if (map_ok && mile_ok && yaw_in) {
            ++st_.enter_run;
        } else {
            st_.enter_run = 0;
        }
        if (st_.stage != Stage::kArmed && st_.enter_run >= std::max(1, p.enter_confirm)) {
            st_.stage = Stage::kArmed;
        }
        if (st_.stage != Stage::kArmed) {
            st_.far_overridden = false;
            return false;
        }

        // ---- 触发：左右都丢 + 上边界距离够近 ----
        const bool both_lost = (!in.left_used && !in.right_used);
        if (both_lost) {
            ++st_.lost_run;
        } else {
            st_.lost_run = 0;
        }
        if (st_.lost_run < std::max(1, p.lost_frames)) {
            st_.far_overridden = false;
            return false;
        }
        // 上边界距离：far 点 y 到 top_row 的垂直距离
        const int far_x = in.frame_cols / 2 + static_cast<int>(p.offset_px);
        const int far_y = in.feedforward_y;
        st_.top_dist = (in.top_row >= 0) ? std::fabs(static_cast<double>(far_y - in.top_row))
                                          : 1e9;
        if (st_.top_dist > p.top_dist_max) {
            st_.far_overridden = false;
            return false;
        }

        // ---- 触发成功 ----
        st_.stage = Stage::kBlind;
        st_.yaw0 = in.yaw_deg;
        st_.far_x = far_x;
        st_.far_y = far_y;
        st_.far_overridden = true;
        return true;
    }

  private:
    State st_;
    double top_row_dist = 0.0;
};

}  // namespace blindright
