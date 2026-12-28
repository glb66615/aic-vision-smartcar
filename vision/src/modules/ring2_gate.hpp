// ring2_gate.hpp — 环岛 2 数字牌的"丢牌后再等多久才压"（v2.15，2026-11-30 现场定）
//
// 现场问题（v2.13 之后）：判据是"距最后一次看见牌超过 delay_ms"，只要牌在等待期里
// **被看见一帧**，计时就从 0 重新算。现场表现：`r2wait` 忽 1 忽 0、`r2d` 掉回 0，
// 800ms 的压牌窗口被一点点吃掉，最后压不上（还是"只压到脚"）。
//
// 改法：**锁存"第一次丢牌的时刻"**，之后同一张牌再闪回来只当噪声 —— 位置差
// <= reset_gap_px 就继续按锁存的时刻算时间；真的换成另一张牌（位置差 > reset_gap_px）
// 才清空、重新等。目标整个失效（hold 到期 / 被 reset）也清空。
//
// 为什么用位置判断"是不是同一张"：环岛 2 那张牌定案后位置基本冻住（在画面下沿），
// 闪回来一帧的坐标和锁存坐标只差几像素；而换一张牌（比如另一边的牌子）差几十像素以上。
// 60px ≈ 半个牌宽，两边都留了余量。
#pragma once

#include <algorithm>
#include <climits>
#include <cstdint>

namespace trackmsg {

struct Ring2GateParams {
    bool enabled = true;      // false = 这套门控不工作（环岛 2 回到行号规则）
    int delay_ms = 220;       // 丢牌后还要等多久才开始压（v3.3 现场：200→220）
    int reset_gap_px = 60;    // 闪回来的位置和锁存位置差超过它 = 换了一张牌，重新等
};

struct Ring2Input {
    bool in_ring2 = false;    // 本帧 ring state == kRound2
    bool target_valid = false;// 数字目标还有效（含 hold 期）
    bool holding = false;     // true = 本帧一个候选都没有（牌看不见了）
    int x = 0;                // 目标位置（俯视图）
    int y = 0;
    std::int64_t now_ms = 0;  // 本帧处理时刻（和 last_seen_ms 同一个钟：steady_clock）
};

struct Ring2Output {
    bool wait = false;        // true = 本帧故意不压
    int age_ms = 0;           // 距"第一次丢牌"多少 ms（HUD 的 r2d）
    bool latched = false;     // true = 已经锁存了丢牌时刻（调试用）
};

class Ring2Gate {
  public:
    Ring2Output step(const Ring2Input& in, const Ring2GateParams& p)
    {
        Ring2Output out;
        // 不在这套门控的作用范围里：清空状态，让下一次进环岛从零开始
        if (!p.enabled || !in.in_ring2 || !in.target_valid) {
            reset();
            return out;
        }

        if (!in.holding) {
            // 牌还看得见
            if (!latched_) return out_with(true, 0, false);   // 还没丢过：等
            // 丢过又看到了：同一张（位置没怎么变）= 闪一下，继续按锁存时刻算；
            // 换了一张 = 重新等。
            const long dx = static_cast<long>(in.x) - x_;
            const long dy = static_cast<long>(in.y) - y_;
            const long gap = static_cast<long>(p.reset_gap_px);
            if (dx * dx + dy * dy > gap * gap) {
                reset();
                return out_with(true, 0, false);
            }
            // 同一张牌闪回来：不重启计时（也不更新锁存坐标）
        } else if (!latched_) {
            latched_ = true;
            loss_ms_ = in.now_ms;
            x_ = in.x;
            y_ = in.y;
        }

        long long age = in.now_ms - loss_ms_;
        if (age < 0) age = 0;
        const int age_ms = static_cast<int>(std::min<long long>(age, INT_MAX));
        out.latched = latched_;
        out.age_ms = age_ms;
        out.wait = age_ms < p.delay_ms;
        return out;
    }

    void reset()
    {
        latched_ = false;
        loss_ms_ = 0;
        x_ = 0;
        y_ = 0;
    }

    bool latched() const { return latched_; }
    int loss_x() const { return x_; }
    int loss_y() const { return y_; }

  private:
    static Ring2Output out_with(bool wait, int age_ms, bool latched)
    {
        Ring2Output o;
        o.wait = wait;
        o.age_ms = age_ms;
        o.latched = latched;
        return o;
    }

    bool latched_ = false;   // 已经锁存过丢牌时刻
    long long loss_ms_ = 0;  // 锁存的丢牌时刻
    int x_ = 0;              // 锁存时的目标位置（判"是不是同一张牌"）
    int y_ = 0;
};

}   // namespace trackmsg
