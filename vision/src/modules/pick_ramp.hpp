// pick_ramp.hpp — 数字瞄准注入的"斜坡化"（纯逻辑，不依赖 OpenCV / ROS，可本机单测）
//
// 为什么要有这一层：
//   数字决策给出的瞄准点原来是以"开关"方式作用在取点上的 —— 目标在时，
//   近端/前馈点一步换成瞄准点；目标走完那一帧，一步换回中线。命令因此带着
//   整个横向偏移量弹回来，表现为"走完贴纸瞬间要拐回去"，弯道里最明显。
//   这一层把注入改成斜坡：目标在时渐入，目标没了渐出。
//
// 关键性质（tests/test_pick_ramp.cpp 逐条卡住）：
//   1) 从未注入过目标时，输出逐字段等于输入 —— 对纯循迹零影响；
//   2) 注入的第一帧直接到位（不做斜坡），起步不被拖慢；
//   3) 目标消失后按 k 指数渐出，fade_frames 帧内回到基准后彻底退场；
//   4) 任何一帧的位移都不超过 k × 剩余距离（无阶跃）。
//
// v2.6（2026-11-29，环岛专项）：
//   现场症状：环岛入口压过数字牌之后又拐了一下，后轮压住内线。
//   成因：岔道行（split_row）本帧不注入 → 渐出 10 帧归零 → 进了环又重新注入，
//         而"从未注入过"的首帧是**一步到位**的，于是等于一次阶跃。
//   改法（只对环岛 1/2 打开，ease_resume=true）：
//     · 渐出到底之后再注入时，从**上一帧实际输出位置**接着走，不再一步到位；
//       由 k 逐帧收敛（k=0.30 时 3 帧到 66%、5 帧到 83%、10 帧到 97%）。
//     · 默认 false：直道/普通岔道的行为与旧版逐帧一致，一点不动。
//   注意：本层只管"重新抓偏移时怎么进"，"岔道期间要不要冻住偏移"在
//   capture_cv.cpp 里决定（那边直接沿用上一帧的注入目标，不让渐出计时器走）。
#pragma once

#include <cmath>

namespace trackmsg {

// 一帧的取点目标值（像素，俯视图坐标）。near/far 各一个点。
struct PickRampInput {
    double near_x = 0.0;
    double near_y = 0.0;
    double far_x = 0.0;
    double far_y = 0.0;
    int shift = 0;        // 瞄准点相对目标行中线的横向偏移（上报用）
    bool injected = false;  // 本帧是否真的在注入瞄准点
    // 该点本帧是否有效。无效时坐标系里没有可信位置（基准值通常是 0），
    // 这时既不能拿它当渐变的起点，也不能拿它当终点 —— 只冻结、不更新。
    bool near_valid = true;
    bool far_valid = true;
};

class PickRamp {
public:
    // 每帧调一次。want 是"这一帧希望取点在哪"（目标在时是瞄准点，否则是基准取点）。
    // k：每帧向 want 靠拢的比例（0<k<=1），fade_frames：目标消失后最多渐出多少帧。
    PickRampInput step(const PickRampInput& want, double k, int fade_frames)
    {
        if (want.injected) fade_ = fade_frames > 0 ? fade_frames : 1;

        if (want.injected || seeded_) {
            if (!seeded_) {
                // v2.6：环岛里"渐出到底之后又重新抓"不许一步到位。
                // 从上一帧实际输出位置起步，交给 k 逐帧收敛（首帧只走 k，不跳）。
                // released_ 只在"真的渐出过一轮"后为真，所以第一次锁定目标
                // （起步/发车）仍然直接到位，和旧版一致。
                const bool eased = ease_resume_ && released_ && have_last_;
                if (eased) {
                    if (want.near_valid) {
                        nx_ = last_.near_x;
                        ny_ = last_.near_y;
                    }
                    if (want.far_valid) {
                        fx_ = last_.far_x;
                        fy_ = last_.far_y;
                    }
                    shift_ = static_cast<double>(last_.shift);
                } else {
                    // 第一帧直接落到目标值：否则起步瞬间取点被"半路"拖住，反而更抖
                    if (want.near_valid) {
                        nx_ = want.near_x;
                        ny_ = want.near_y;
                    }
                    if (want.far_valid) {
                        fx_ = want.far_x;
                        fy_ = want.far_y;
                    }
                    shift_ = static_cast<double>(want.shift);
                }
                seeded_ = true;
                released_ = false;
                if (eased) {
                    // 渐入首帧就走一格：否则白等一帧（车多走 33ms 直道），
                    // 而且那多出来的一帧会让人以为"反应慢"。
                    const double step = clamp_rate(k);
                    if (want.near_valid) {
                        nx_ += step * (want.near_x - nx_);
                        ny_ += step * (want.near_y - ny_);
                    }
                    if (want.far_valid) {
                        fx_ += step * (want.far_x - fx_);
                        fy_ += step * (want.far_y - fy_);
                    }
                    shift_ += step * (static_cast<double>(want.shift) - shift_);
                }
            } else {
                const double step = clamp_rate(k);
                // 无效点冻结内部状态：一帧断线不应该把斜坡起点拉到 0，
                // 否则点回来的第一帧要走一大段，反而制造新的跳变。
                if (want.near_valid) {
                    nx_ += step * (want.near_x - nx_);
                    ny_ += step * (want.near_y - ny_);
                }
                if (want.far_valid) {
                    fx_ += step * (want.far_x - fx_);
                    fy_ += step * (want.far_y - fy_);
                }
                shift_ += step * (static_cast<double>(want.shift) - shift_);
            }
            PickRampInput out;
            // 无效点直接透传目标值：反正控制层不会用它，冻着的内部值留给它复活时接着走
            out.near_x = want.near_valid ? nx_ : want.near_x;
            out.near_y = want.near_valid ? ny_ : want.near_y;
            out.far_x = want.far_valid ? fx_ : want.far_x;
            out.far_y = want.far_valid ? fy_ : want.far_y;
            out.shift = static_cast<int>(std::lround(shift_));
            out.injected = want.injected;
            out.near_valid = want.near_valid;
            out.far_valid = want.far_valid;
            // 渐出到底：清状态让基准值独占（本帧输出的仍是渐变值，坐标不跳）
            if (!want.injected && --fade_ <= 0) {
                seeded_ = false;
                fade_ = 0;
                shift_ = 0.0;
                out.shift = 0;
                released_ = true;   // 记下"真的渐出过一轮"，下次注入按渐入处理
            }
            last_ = out;
            have_last_ = true;
            return out;
        }
        // 一路没注入过：原样放行（纯循迹行为与加这层之前完全一致）
        last_ = want;
        have_last_ = true;
        return want;
    }

    // 是否还在"注入态"（含正在渐出的残留）。false = 取点已完全交还基准值。
    bool active() const { return seeded_; }

    // 是否刚经历过一轮渐出（下一次注入会走"渐入"分支）。调试用。
    bool released() const { return released_; }

    // v2.6：环岛 1/2 期间打开 —— 重新抓偏移时渐入而不是一步到位。
    // 直道/普通岔道保持 false，行为与旧版完全一致。
    void set_ease_resume(bool on) { ease_resume_ = on; }
    bool ease_resume() const { return ease_resume_; }

    void reset()
    {
        nx_ = ny_ = fx_ = fy_ = shift_ = 0.0;
        seeded_ = false;
        fade_ = 0;
        released_ = false;
        have_last_ = false;
        last_ = PickRampInput{};
    }

private:
    static double clamp_rate(double k)
    {
        if (!(k > 0.0)) return 0.0;   // NaN 也走这里
        return k > 1.0 ? 1.0 : k;
    }

    double nx_ = 0.0, ny_ = 0.0, fx_ = 0.0, fy_ = 0.0, shift_ = 0.0;
    bool seeded_ = false;
    int fade_ = 0;
    // v2.6：渐入支持
    bool ease_resume_ = false;   // 是否启用"渐出后渐入"（只环岛 1/2 打开）
    bool released_ = false;      // 是否刚渐出到底过
    bool have_last_ = false;     // last_ 是否有效
    PickRampInput last_{};       // 上一帧实际输出（重新注入时的起点）
};

}  // namespace trackmsg
