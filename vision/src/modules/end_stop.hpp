#pragma once
// 赛道到头停车：用「路的上边缘线」实时判定（m04255~m04272 定稿）。
//
// 2026-11-27：拐点算法整体删除，武装环节一并去掉。观察窗口固定为整幅宽度，
// 上电为 UNARMED，首次测到上边缘即转入 ARMED（8081 显示"等线"），拐点不再参与任何判定。
//
// 停车判据（任一成立）：
//   a. 上边缘行 >= top_row（默认 240 = 画面最底行，画面行号 0..239）连续 confirm_frames 帧；
//   b. 整幅掩码全黑（白像素占比 <= all_black_ratio，默认 0.5%）连续 gone_frames 帧
//      —— 车冲出赛道/越过尽头，镜头里什么都没有了（m05102 追加）；
//   c. 窗口里“没路了”——路列数 < min_road_cols 连续 gone_frames 帧。
//      （c 会先要求“至少看见过一次上边缘”。）
//
// 判据 b 走独立入口 update_black()：未见过画面时不会停（seen_road_ 守卫），
// 避免开机头两帧、镜头被挡、自动曝光没起来时误锁死。
//
// 2026-11-29 现场追加「起点里程门控」：
//   update(..., allow_stop) 的 allow_stop=false 时，视觉条件照样检测（上边缘/全黑/没路都
//   照常累计、/state 照常上报），但**不真正转 STOPPED**，只把 blocked_ 置 1；
//   条件消失时计数按原逻辑清零，所以门控放开后不会因为旧计数立刻误停。
//   门控量由主程序算（"从开始累计脉冲 >= stop_final_min_pulses"），本头文件不依赖编码器。

//
// 分母为什么是“路列数”而不是窗口宽度（补钉 A）：斜窄路上窗口必然一半是黑的，
// 用窗口宽做分母，行占比就被黑区压到 50% 门槛上下，路再走偏一点就误判“线没了”。
// 路列 = 这一列里白像素占窗口行数的比例 >= col_white_ratio（默认 50%）的列。
//
// 回退保护：车只会往前，上边缘只会往下走；某帧算出的行比上一帧**上跳**超过 regress_rows
// 行，判为别的白东西（对面车、纸片、反光），本帧丢弃、沿用上一帧。
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace trackmsg {

enum class EndStopState : std::uint8_t { kIdle = 0, kArmed = 1, kStopped = 2 };

// /state 里用的字符串，和上位机状态表三态一一对应
inline const char* end_stop_state_name(EndStopState state)
{
    switch (state) {
        case EndStopState::kIdle: return "UNARMED";
        case EndStopState::kArmed: return "ARMED";
        default: return "STOPPED";
    }
}

struct EndStopConfig {
    double row_ratio = 0.50;             // 一行白占比 >= 该值才算“这行是路”
    int top_row = 240;                   // 上边缘行 >= 该值算“到头”（画面绝对行；240 = 到画面最底行）
    int confirm_frames = 2;              // 上边缘到顶需连续帧数
    int regress_rows = 3;                // 上边缘允许回退的行数，超过判为假线
    double col_white_ratio = 0.50;       // 一列白占比 >= 该值才算“路列”
    int min_road_cols = 30;              // 路列数 < 该值算“窗口里没路了”
    int gone_frames = 2;                 // 连续多少帧没路才算线真消失
    double all_black_ratio = 0.005;      // 整幅掩码白像素占比 <= 该值算“画面全黑”
    int frame_width = 320;
    int frame_height = 240;
};

class EndStopDetector {
  public:
    explicit EndStopDetector(const EndStopConfig& config = EndStopConfig{}) : config_(config)
    {
        // 拐点武装删除后：观察窗口固定整幅宽度，状态由 update() 在首次测到上边缘时自行进入 ARMED。
        band_x0_ = 0;
        band_x1_ = std::max(0, config_.frame_width - 1);
    }

    const EndStopConfig& config() const { return config_; }
    // 主程序每帧按 /params 重建一份配置传进来（在线可调）
    void set_config(const EndStopConfig& config) { config_ = config; }

    // 判停：band 每行的白像素数（长度 rows）＋ band 内“路列数”（主程序在掩码上统计好）。
    // 分母用路列数而不是 band 宽：斜窄路只占窗口一部分时，行占比不会被黑区压低，
    // 窗口偏心也不会把“路窄”误判成“路没了”。
    // mask_white_ratio：整幅掩码的白像素占比，用于“画面全黑”判据（不传 = 按有画面处理）。
    // allow_stop：起点里程门控（false = 视觉条件满足也只记 blocked，不转 STOPPED）。
    // 返回 true 表示已停车。
    bool update(int rows, int roi_top, const int* band_white, int road_cols,
                double mask_white_ratio = 1.0, bool allow_stop = true)
    {
        if (state_ == EndStopState::kStopped) return true;
        blocked_ = false;   // 每帧重算：条件仍满足且门控没开时下面会再置 1
        // 判据 b 的实现在 update_black()（含 seen_road_ 守卫与计数）。
        if (update_black(mask_white_ratio, allow_stop)) return true;
        if (mask_white_ratio <= config_.all_black_ratio) return false;   // 黑帧不再判 a/c

        const int band_w = band_x1_ - band_x0_ + 1;
        road_cols_ = std::clamp(road_cols, 0, band_w);
        const bool road_ok = road_cols_ >= std::max(1, config_.min_road_cols);
        const int need = std::max(1, static_cast<int>(std::ceil(config_.row_ratio * std::max(1, road_cols_))));
        int found = -1;
        if (road_ok && band_white != nullptr && rows > 0) {
            for (int r = 0; r < rows; ++r) {
                if (band_white[r] >= need) {   // 这一行里过半路宽是白 → 路上边缘
                    found = r + roi_top;       // 换算成画面绝对行
                    break;
                }
            }
        }

        if (found < 0) {
            // 路列太少（路扫出窗口）：线消失。
            // 先要求已看见过一次，否则首帧窗口位置不合适就可能立刻停机；再连续 gone_frames 帧确认，
            // 避免车身快速侧倾时的一帧抖动直接停机。
            // confirm_ 必须在"没测到上边缘"时清零：到顶判据是**连续**帧，旧写法让
            // "到顶 1 帧 → 中间 N 帧没路 → 再到顶" 也能凑满 confirm，提前 1 帧停。
            confirm_ = 0;
            ++miss_;
            if (seen_row_ && miss_ >= std::max(1, config_.gone_frames)) {
                if (allow_stop) {
                    state_ = EndStopState::kStopped;
                } else {
                    blocked_ = true;   // 视觉到头条件到，但起点里程门控没放行
                }
            }
            return state_ == EndStopState::kStopped;
        }

        miss_ = 0;
        seen_row_ = true;
        if (prev_top_ >= 0 && found < prev_top_ - config_.regress_rows) {
            found = prev_top_;              // 上跳太多：这不是墙根，沿用上一帧
        } else {
            prev_top_ = found;
        }
        top_ = found;
        if (state_ == EndStopState::kIdle) state_ = EndStopState::kArmed;

        // 目标行 240 = “到底”（m04920）：画面行号最大只有 239，所以实际门槛取
        // min(top_row, frame_height-1)，240 等价于“到画面最底行就停”。
        const int target_row = std::min(config_.top_row, std::max(0, config_.frame_height - 1));
        if (top_ >= target_row) {
            if (++confirm_ >= std::max(1, config_.confirm_frames)) {
                if (allow_stop) {
                    state_ = EndStopState::kStopped;
                } else {
                    blocked_ = true;   // 同上：等里程门控
                }
            }
        } else {
            confirm_ = 0;
        }
        return state_ == EndStopState::kStopped;
    }

    // ③ 独立的“画面全黑”判停（v2.6，2026-11-25）：**不需要先武装**。
    // 现场诉求：车直接冲进黑区（没经过需要武装的弯口）也要能停。
    // 守卫 seen_road_：必须先见过一帧白占比 > all_black_ratio 的画面，之后才开始数黑帧。
    //   —— 开机头两帧掩码本来就是空的，镜头被手挡住、自动曝光还没起来也一样，
    //      没有这道守卫会在上电瞬间直接锁死停车，只能重启恢复。
    // allow_stop：起点里程门控（false = 黑帧计数照常，但不转 STOPPED，只置 blocked）。
    // 返回 true 表示已停车。
    bool update_black(double mask_white_ratio, bool allow_stop = true)
    {
        last_white_ratio_ = mask_white_ratio;
        if (state_ == EndStopState::kStopped) return true;
        blocked_ = false;
        if (mask_white_ratio > config_.all_black_ratio) {
            seen_road_ = true;
            black_ = 0;
            return false;
        }
        if (!seen_road_) return false;   // 还没见过画面：不数黑帧（计数也不涨）
        if (++black_ >= std::max(1, config_.gone_frames)) {
            if (allow_stop) {
                state_ = EndStopState::kStopped;
            } else {
                blocked_ = true;   // 全黑条件到，但起点里程门控没放行
            }
        }
        return state_ == EndStopState::kStopped;
    }

    // ---- 只读访问 ----
    EndStopState state() const { return state_; }
    const char* state_name() const { return end_stop_state_name(state_); }
    bool armed() const { return state_ != EndStopState::kIdle; }
    bool stopped() const { return state_ == EndStopState::kStopped; }
    // 1 = 视觉到头条件已满足，但被起点里程门控挡住（只在某一帧 allow_stop=false 时有效）：
    // /state.stop.blocked 与 8081 HUD 用它显示"等里程"。
    bool blocked() const { return blocked_; }
    // 当前上边缘画面行；-1 = 本帧没测到（整片黑）
    int top() const { return top_; }
    int band_x0() const { return armed() ? band_x0_ : -1; }
    int band_x1() const { return armed() ? band_x1_ : -1; }
    int confirm() const { return confirm_; }
    int miss() const { return miss_; }
    // 连续“整幅全黑”的帧数（判据 b 的计数）
    int black_frames() const { return black_; }
    // 本帧 band 内“路列”（白占比达标的列）数量，/state 里用于调试
    int road_cols() const { return road_cols_; }
    // 最近一帧的整幅白占比（/state.stop.white，现场定 all_black_ratio 就靠它）
    double last_white_ratio() const { return last_white_ratio_; }
    // 是否已经见过“有画面”的帧（全黑判据的守卫状态，调试用）
    bool seen_road() const { return seen_road_; }

    void reset() { *this = EndStopDetector(config_); }

  private:
    EndStopConfig config_;
    EndStopState state_ = EndStopState::kIdle;
    int band_x0_ = -1;
    int band_x1_ = -1;
    int top_ = -1;
    int prev_top_ = -1;
    int confirm_ = 0;
    int miss_ = 0;
    int black_ = 0;
    int road_cols_ = 0;
    bool seen_row_ = false;
    // 全黑判据（update_black）的状态：见过画面没有 + 最近一帧整幅白占比
    bool seen_road_ = false;
    double last_white_ratio_ = 1.0;
    // 起点里程门控：本帧视觉到头条件满足但 allow_stop=false（/state.stop.blocked）
    bool blocked_ = false;
};

}  // namespace trackmsg