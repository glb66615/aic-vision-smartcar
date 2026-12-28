#pragma once
// red_avoid.hpp — 红区避让（v4.0，2026-11-29 现场定稿方案）
//
// 现场定稿的四步逻辑（不再横推瞄准点）：
//   1. **触发**：红区框的**近边（底行）过了触发线**，且横向落在车道内，连续 enter_frames 帧命中才触发。
//      v2.14 起默认用**原图**行号（`trigger_row_raw`，默认 200）判触发 —— 现场口径
//      "直接在原图上面控制"：原图行号就是预览里看到的那条框底边，不会被 IPM 标定区
//      钳位/外推搞歪；`trigger_raw=0` 时退回俯视图行号（`trigger_row`，默认 210）。
//   2. **动作**：只用"不是红区的那一侧"边线重建中线 —— 红区在左就用右边线、在右就用左边线，
//      中线放到离自由侧边线 corridor_px/2 的位置（默认 corridor=65 → 车中心离边线 32.5px）。
//      红区那一侧的边线完全不参与布线。
//   3. **保持**：触发后固定 single_frames 帧（默认 24 ≈ 800ms @30fps），这期间红区检测丢了也不改回。
//   4. **回正**：到期后 release_frames 帧里把"虚宽"从 corridor 渐回车道宽，再放开单边、回到双边循迹。
//      v2.14：默认 12 → **5 帧**（≈167ms，现场口径"恢复正常应该慢慢恢复，5 帧里面完成就行"）。
//
// 为什么要"虚宽渐入渐出"：单边布线中线 = 自由侧边线 ∓ 虚宽/2。虚宽直接从车道宽(≈160)
// 跳到 65，会让取点一帧横移 ~47px —— 转向阶跃。虚宽在 enter_ramp_frames / release_frames
// 内线性渐变，指令自然就是斜的，不用再叠一层平滑（两处平滑会变成二阶滞后，现场调不动）。
//
// 一只红区只避一次：触发后要连续 rearm_frames 帧没命中（红区已经过去/消失）才重新武装；
// 若命中框横向中心离上次触发的框超过 rearm_x_gap，视为"换了一只红区"，立即重新武装。
//
// 坐标口径：输入是**俯视图**坐标（原图红区框先经 ipm_h 投过去，和数字贴纸/8080 画框一致）。
// x 向右为正，行号与画面一致（小 = 远，大 = 近）。
//
// 输出不做任何平滑：主程序每帧把 out.side / out.corridor 交给 RoadTracker 的
// set_single_edge() / set_single_half_override()，由逐行布线去执行。
//
// 绕不开怎么办：自由侧剩的缝比走廊窄时按**缝中心**走（corridor = 缝宽），缝容不下整车时
// clamped=1 只做标记；任何情况下都不朝红区方向让 —— 缝中心是唯一能做的事。
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace trackmsg {

struct RedAvoidConfig {
    bool enable = true;
    // v2.14（2026-11-30 现场定）：**触发改用原图行号**。
    // 现场口径："直接在原图上面控制，检测框下边缘接近 200 行以下就触发"。
    // 为什么：俯视图行号在红区贴到车头时会被钳在标定区底边（饱和在 236~239），
    // 横向还是外推值；原图行号就是预览里看到的那条框底边，直观、不会被钳。
    // 1 = 用 box.row_raw（原图行）判触发；0 = 退回用 box.row（俯视图行）。
    bool trigger_raw = true;
    // 原图触发线（原图行号 0~239，越大越靠近车）。
    // 2026-12-02 现场定：220 → **200**。220 实测只有红区贴到画面最下沿（240）时达得到，
    // 等于"已经压上去才开始躲"，太晚；200 让避让提前起步。
    // 必须和 platform/gcs_control.hpp 的 red_avoid_trigger_row_raw 保持一致 —— 运行时
    // 真正生效的是 gcs 那个（每帧 set_config 灌进来），这里只是"不走 set_config 的调用方"
    // （单元测试、以后的新入口）看到的默认值。
    int trigger_row_raw = 200;
    // 俯视图触发线（trigger_raw=0 时生效；0 = 关闭触发）。
    // 和 near_offset_y=210 同一口径：红区近边压到近端取点行时才开始躲。
    int trigger_row = 210;
    int enter_frames = 2;             // 连续命中多少帧才触发（单帧误检不动作）
    // 自由侧走廊宽度（像素）：中线离自由侧边线的距离 = 本值/2。
    // 现场实测红区旁边剩下的缝约 65px（车道 ≈160、红区 ≈95）。
    double corridor_px = 65.0;
    int single_frames = 24;           // 触发后保持单边的帧数（30fps → 800ms，2026-11-29 现场定）
    int release_frames = 5;           // 到期后虚宽由走廊渐回车道宽的帧数（v2.14：12→5，≈167ms）
    int enter_ramp_frames = 8;        // 触发时虚宽由车道宽渐到走廊的帧数（≈270ms）
    int rearm_frames = 12;            // 触发后连续多少帧没命中才重新武装（一只红区只避一次）
    double rearm_x_gap = 60.0;        // 命中框中心与上次触发框中心差超过它 = 换了一只红区
    double lane_margin_px = 8.0;      // 触发时判"红区在车道内"的边距
    // 车身半宽（像素，俯视图）：只用来判"自由侧缝容不容得下整车"（clamped 标记）。
    // 布线本身不直接用它：走廊宽已经包含车身余量（65 = 36 车宽 + 两侧各 ~14.5）。
    double car_half_width_px = 18.0;
};

enum class RedAvoidState : std::uint8_t { kIdle = 0, kAvoid = 1, kRelease = 2 };

// /state 里用的字符串，和上位机显示一一对应
inline const char* red_avoid_state_name(RedAvoidState state)
{
    switch (state) {
        case RedAvoidState::kAvoid: return "AVOID";
        case RedAvoidState::kRelease: return "RELEASE";
        default: return "IDLE";
    }
}

// 一个红区（俯视图坐标）。row = 框底行（离车最近的那条边），area = 像素面积。
struct RedBox {
    bool valid = false;
    double x0 = 0.0;
    double x1 = 0.0;
    int row = 0;
    int area = 0;
    double y0 = 0.0;   // 框 top 行（只给上位机/8080 画整只框用，算法本身不用）
    int row_raw = -1;  // v2.14：原图坐标的**框底行**（触发用；-1 = 没量到，回退俯视图行）
};

struct RedAvoidOutput {
    int state = 0;      // 0=IDLE 1=AVOID(单边避让) 2=RELEASE(虚宽渐出回正)
    int side = 0;       // 单边：-1 = 用左边线、+1 = 用右边线、0 = 不用单边
    int corridor = 0;   // 本帧生效的走廊宽（像素，0 = 不覆盖车道宽模型；半宽 = corridor/2）
    int valid = 0;      // 1 = 本帧真的命中触发条件（红区框底行过线且横向在车道内）
    int hold = 0;       // AVOID 剩余帧数（到 0 后进 RELEASE；其它状态为 0）
    int clamped = 0;    // 1 = 自由侧缝容不下整车（只标记，仍然按缝中心走）
    int gap = 0;        // 触发时自由侧剩余缝宽（像素，调试用）
    int row = -1;       // 本帧红区框底行（俯视图；没看到红区为 -1）
    int row_raw = -1;   // 本帧红区框底行（原图；没看到红区为 -1）
};

class RedAvoider {
  public:
    explicit RedAvoider(const RedAvoidConfig& config = RedAvoidConfig{}) : config_(config) {}

    const RedAvoidConfig& config() const { return config_; }
    // 主程序每帧按 /params 重建一份传进来（在线可调）
    void set_config(const RedAvoidConfig& config) { config_ = config; }

    // 每帧调一次。box.valid=false 表示本帧没看到红区（避让窗口内照样继续）。
    // cx = 红区所在行的中线（只用于车道边界不可信时的兜底）；
    // ll/rr = 触发探针行的车道左右边界；lane_width_px = 车道宽模型（虚宽渐变的起点）。
    RedAvoidOutput step(const RedBox& box, double cx, double ll, double rr, int lane_width_px)
    {
        RedAvoidOutput out;
        out.row = box.valid ? box.row : -1;
        out.row_raw = box.valid ? box.row_raw : -1;
        if (!config_.enable) {
            reset();
            return out;
        }

        lane_width_ = std::clamp(lane_width_px > 0 ? lane_width_px : 160, 40, 400);
        // 触发探针行的车道边界：红区在路面掩码里是个洞，直接量那一行往往只量到半条车道；
        // 边界宽得离谱/窄得离谱都不可信，退回"中线 ± 半车道宽"模型。
        double lo = std::min(ll, rr);
        double hi = std::max(ll, rr);
        if (!std::isfinite(lo) || !std::isfinite(hi) || hi - lo < lane_width_ * 3.0 / 5.0) {
            lo = cx - lane_width_ * 0.5;
            hi = cx + lane_width_ * 0.5;
        }
        const bool hit = hit_ok(box, lo, hi);
        out.valid = hit ? 1 : 0;

        switch (state_) {
            case RedAvoidState::kIdle:
                update_idle(box, hit, lo, hi);
                break;
            case RedAvoidState::kAvoid:
                ++frames_;
                if (frames_ >= std::max(1, config_.single_frames)) {
                    if (config_.release_frames <= 0) {
                        finish();
                    } else {
                        state_ = RedAvoidState::kRelease;
                        rel_ = 0;
                    }
                }
                break;
            case RedAvoidState::kRelease:
                ++rel_;
                if (rel_ > std::max(1, config_.release_frames)) finish();
                break;
        }

        out.state = static_cast<int>(state_);
        if (state_ != RedAvoidState::kIdle) {
            out.side = side_;
            out.corridor = corridor_now();
            out.hold = hold_left();
            out.clamped = clamped_ ? 1 : 0;
            out.gap = static_cast<int>(std::lround(free_gap_));
        }
        return out;
    }

    // ---- 只读访问（/state 与日志用）----
    RedAvoidState state() const { return state_; }
    const char* state_name() const { return red_avoid_state_name(state_); }
    bool avoiding() const { return state_ != RedAvoidState::kIdle; }
    int side() const { return state_ == RedAvoidState::kIdle ? 0 : side_; }
    int corridor() const { return corridor_now(); }
    int hold_left() const
    {
        if (state_ != RedAvoidState::kAvoid) return 0;
        return std::max(0, std::max(1, config_.single_frames) - frames_);
    }
    bool clamped() const { return state_ != RedAvoidState::kIdle && clamped_; }
    bool armed() const { return armed_; }
    int hit_frames() const { return hit_; }
    int rearm_clear_frames() const { return clear_; }
    double free_gap_px() const { return free_gap_; }
    double lane_width_px() const { return lane_width_; }

    void reset() { *this = RedAvoider(config_); }

  private:
    static double box_mid(const RedBox& box) { return 0.5 * (box.x0 + box.x1); }

    // 这个红区算不算"要躲的"：底行过触发行，且横向范围落在车道内（留 lane_margin）。
    // v2.14：底行默认取**原图**行号（box.row_raw），没有就退回俯视图行号。
    bool hit_ok(const RedBox& box, double ll, double rr) const
    {
        if (!box.valid) return false;
        int row = 0;
        int thr = 0;
        if (config_.trigger_raw && box.row_raw >= 0) {
            row = box.row_raw;
            thr = config_.trigger_row_raw;
        } else {
            row = box.row;
            thr = config_.trigger_row;
        }
        if (thr <= 0) return false;   // 0 = 关闭触发行
        if (row < thr) return false;
        const double lo = ll + config_.lane_margin_px;
        const double hi = rr - config_.lane_margin_px;
        if (!(hi > lo)) return false;
        if (box.x1 <= lo || box.x0 >= hi) return false;
        return true;
    }

    void update_idle(const RedBox& box, bool hit, double ll, double rr)
    {
        if (!armed_) {
            // 触发过一只红区之后要重新武装：等它彻底离开（连续 rearm_frames 帧没命中），
            // 或者命中框横向中心明显换了一只红区 —— 否则脚下那只红区会被反复触发。
            if (hit) {
                clear_ = 0;
                if (std::fabs(box_mid(box) - last_mid_) >= config_.rearm_x_gap) armed_ = true;
            } else if (++clear_ >= std::max(1, config_.rearm_frames)) {
                armed_ = true;
                clear_ = 0;
            }
        }
        if (!armed_) return;
        if (hit) {
            if (hit_ < config_.enter_frames) ++hit_;
        } else {
            hit_ = 0;
        }
        if (hit_ < std::max(1, config_.enter_frames)) return;

        // ---- 触发：选自由侧 + 锁走廊 ----
        const double left_free = box.x0 - ll;    // 红区左边剩下的缝（用左边线能走多宽）
        const double right_free = rr - box.x1;   // 红区右边剩下的缝
        side_ = (right_free >= left_free) ? 1 : -1;   // 自由侧：哪边缝大往哪边走
        free_gap_ = std::max(left_free, right_free);
        // 缝比走廊窄时按缝中心走：corridor = 缝宽（中线离自由侧边线 = 缝宽/2）。
        // 下限 8px 防止自由侧边界不可信时把中线贴到边线上。
        corridor_target_ = std::max(8.0, std::min(config_.corridor_px, free_gap_));
        clamped_ = free_gap_ < 2.0 * std::max(0.0, config_.car_half_width_px) + 4.0;
        hit_ = 0;
        frames_ = 0;
        rel_ = 0;
        state_ = RedAvoidState::kAvoid;
        armed_ = false;
        clear_ = 0;
        last_mid_ = box_mid(box);
    }

    void finish()
    {
        state_ = RedAvoidState::kIdle;
        side_ = 0;
        corridor_target_ = 0.0;
        free_gap_ = 0.0;
        clamped_ = false;
        frames_ = 0;
        rel_ = 0;
        hit_ = 0;
    }

    // 本帧虚宽：AVOID 前 enter_ramp_frames 帧从车道宽渐到走廊；RELEASE 期间从走廊渐回车道宽。
    int corridor_now() const
    {
        if (state_ == RedAvoidState::kAvoid) {
            const int ramp = std::max(1, config_.enter_ramp_frames);
            if (frames_ < ramp) {
                const double t = std::min(1.0, static_cast<double>(frames_ + 1) / ramp);
                return static_cast<int>(std::lround(
                    lane_width_ + (corridor_target_ - lane_width_) * t));
            }
            return static_cast<int>(std::lround(corridor_target_));
        }
        if (state_ == RedAvoidState::kRelease) {
            const int rel = std::max(1, config_.release_frames);
            const double t = std::min(1.0, static_cast<double>(rel_) / rel);
            return static_cast<int>(std::lround(
                corridor_target_ + (lane_width_ - corridor_target_) * t));
        }
        return 0;
    }

    RedAvoidConfig config_;
    RedAvoidState state_ = RedAvoidState::kIdle;
    int hit_ = 0;            // 连续命中帧数（触发确认）
    int frames_ = 0;         // AVOID 已经过的帧数
    int rel_ = 0;            // RELEASE 已经过的帧数
    int clear_ = 0;          // 触发后连续未命中帧数（重新武装用）
    bool armed_ = true;      // 是否允许触发
    int side_ = 0;           // 锁定的自由侧（-1 左 / +1 右）
    double corridor_target_ = 0.0;   // 锁定的走廊宽
    double free_gap_ = 0.0;          // 触发时的自由侧缝宽
    double last_mid_ = 1e9;          // 上次触发框的横向中心（换红区判据）
    bool clamped_ = false;
    int lane_width_ = 160;   // 本次 step 的车道宽模型（只在 ramp 里用）
};

}   // namespace trackmsg
