// 数字大小决策（纯逻辑，不依赖 OpenCV / ROS，可本机单测）
//
// 职责：把"这一帧认出了哪些数字"收敛成"现在要往哪张贴纸压过去"。
//
// 为什么单独一层：
//   识别层每帧给出的是"若干张贴纸 + 各自的数字 + 是否已判定"，噪声大、会闪、
//   贴纸被压过去之后还会消失。直接拿它去改中线，车会来回摆。
//   这一层负责：选谁、什么时候换、丢了之后还要不要坚持 —— 全部是状态机逻辑，
//   与图像处理无关，所以能脱离板子写单测。
//
// 选目标规则（宁稳勿快）：
//   1) 单帧概率过门限（digit != 0）就锁定；误锁由"更大数字立即改判"兜底
//   2) 数字大的优先；一样大就选框面积大的（= 更近）
//   3) 已经锁定目标时，新候选必须领先 >= hysteresis 才改判，防止 5/6 之间反复横跳
//   4) 目标丢了不立刻放弃：hold_ms 内沿用它最后的位置，之后再回纯循迹
//   5) 观测太旧（> max_obs_age_ms）视同"没看到"：俯视图是相机系，车在动，
//      旧坐标会指向贴纸身后的位置，还会让"换远端点还是近端点"的分支选错
//   6) v3.1：位置由调用方每帧用**当前帧检测**填（x/y），标签（digit/decided）
//      仍来自 worker 的旧帧 —— 年龄门限只淘汰旧标签，不把新位置一起判死
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace trackmsg {

// 贴纸在俯视图里的位置与尺度（给"标签配对"用，纯数据、不依赖 OpenCV）。
struct LabelPos {
    float x = 0.f;
    float y = 0.f;
    float size = 0.f;   // 贴纸在俯视图里的尺度（px，取框的长边），用来把匹配容差按远近缩放
};

// 把"上一批识别结果里的标签"一对一分配给"本帧检测到的位置"。
//
// 为什么要单独压出这个函数：
//   识别（CNN）跑在 worker 线程、滞后一两帧，但检测（hsv_targets）每帧都有。
//   v3.1 起位置用本帧的、标签用旧的，于是每帧都要把两批框"对上号"。
//   原来的写法是遍历本帧框、遇到第一个容差内的旧标签就抢 —— 结果跟**输入顺序**有关：
//   一张新贴纸可能先把旧贴纸的标签抢走，真正的旧贴纸反而"没标签"，
//   决策层就会拿错数字（两张贴纸挨得近时尤其明显）。
//
// 这里的做法是先把**所有**"位置-标签"候选对按距离排好，再从近到远分配：
//   1) 全局最近优先，一对一，结果与输入顺序无关；
//   2) 容差随框大小缩放：tol = min(max_tol, max(base_tol, gain*max(size_cur, size_old)))，
//      远处框小、容差小；近处框大、几帧里位移也大，容差跟着放大，但封顶防止
//      把隔壁车道的标签也吸过来。
//   3) 返回 cur 每一项匹配到的 old 下标，-1 = 没配上（新出现/太远）。
inline std::vector<int> assign_labels_nearest(const std::vector<LabelPos>& cur,
                                              const std::vector<LabelPos>& old,
                                              double base_tol_px = 70.0,
                                              double size_gain = 1.5,
                                              double max_tol_px = 110.0)
{
    std::vector<int> match(cur.size(), -1);
    if (cur.empty() || old.empty()) return match;

    struct Pair {
        double d2 = 0.0;
        int cur_index = -1;
        int old_index = -1;
    };
    std::vector<Pair> pairs;
    pairs.reserve(cur.size() * old.size());
    for (std::size_t i = 0; i < cur.size(); ++i) {
        for (std::size_t j = 0; j < old.size(); ++j) {
            const double dx = static_cast<double>(cur[i].x) - old[j].x;
            const double dy = static_cast<double>(cur[i].y) - old[j].y;
            const double d2 = dx * dx + dy * dy;
            const double size = std::max(static_cast<double>(cur[i].size),
                                         static_cast<double>(old[j].size));
            const double tol = std::min(
                max_tol_px,
                std::max(base_tol_px, size_gain * size));
            if (d2 <= tol * tol) {
                pairs.push_back(Pair{d2, static_cast<int>(i), static_cast<int>(j)});
            }
        }
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) {
        return a.d2 < b.d2;
    });

    std::vector<char> cur_used(cur.size(), 0);
    std::vector<char> old_used(old.size(), 0);
    for (const Pair& p : pairs) {
        if (cur_used[static_cast<std::size_t>(p.cur_index)] ||
            old_used[static_cast<std::size_t>(p.old_index)]) {
            continue;
        }
        cur_used[static_cast<std::size_t>(p.cur_index)] = 1;
        old_used[static_cast<std::size_t>(p.old_index)] = 1;
        match[static_cast<std::size_t>(p.cur_index)] = p.old_index;
    }
    return match;
}

// 识别层给进来的一条观测（坐标是俯视图 320x240 系）
struct DigitObs {
    int digit = 0;      // 1~8
    bool decided = false;
    float prob = 0.f;
    // v3.2 恢复（2026-11-29）：识别层判"有牌但读不出"（圆盘里几乎没有字形像素）。
    // 这类观测 digit=0、decided=false，**但位置是有效的** —— 依然是一张贴纸，
    // 压上去照样能拿分。digit_target 把它当"最低优先级目标"。
    bool unreadable = false;
    int x = 0;          // 贴纸中心（俯视图；蓝圆圆心或检测框中心）
    int y = 0;
    int w = 0;          // 框宽（用来判断远近：越大越近）
    int h = 0;
    // 这条观测的**标签**是哪一帧识别出来的（ms），0 = 用批量 stamp。
    // v3.1：位置改用当前帧检测后，x/y 是本帧的，但 digit/decided 仍来自 worker 的旧帧；
    // 年龄门限只约束标签，不再把位置一起判过期。
    std::int64_t stamp_ms = 0;
};

struct DigitTargetParams {
    bool enable = true;          // 总开关；关掉等于完全不影响循迹
    double alpha = 1.0;          // 瞄准强度：0 = 纯循迹，1 = 取点完全压到贴纸中心
    int edge_margin = 10;        // 距赛道边缘至少留几像素
    int hold_ms = 600;           // 目标消失后还沿用多久
    int switch_hysteresis = 1;   // 改判需要领先几个数字
    // 标签最大允许年龄（ms）：识别在 worker 线程里跑，结果天然滞后若干帧。
    // v3.1 起位置由当前帧检测提供，这里只管"这个数字标签还能不能采信"。
    // 500 = 5 个 10Hz 识别周期，容忍 worker 偶发丢帧；位置不是旧的，所以放宽是安全的。
    int max_obs_age_ms = 500;
    // v2.8（2026-11-29 现场定）：**锁定行**。目标一旦走到 y >= commit_row（更近），
    // 就"定案"：不再改判、不再换牌，只按位置跟住那一张，把当时选好的数字用到底。
    // 现场口径："180 行之前把数字选好，180 行以下直接用选好的那个去压。"
    // 0 = 关闭（回到 v3.2 的"每帧都能改判"）。
    // 默认值与板端 tuning（gcs_control.hpp 的 digit_commit_row）保持一致，
    // v3.3（2026-11-30）现场从 160 挪到 180。
    int commit_row = 180;
};

struct DigitTargetState {
    int digit = 0;            // 当前目标数字；0 = 没有目标（unreadable 时也是 0）
    // v3.2 恢复：当前跟的是一张"读不出"的牌（digit 恒为 0，但依然要瞄准去压）
    bool unreadable = false;
    int x = 0;                // 目标位置（低通后）
    int y = 0;
    int raw_x = 0;            // 本帧观测到的原始位置（调试用）
    int raw_y = 0;
    bool valid = false;       // 本帧是否有可用的目标（含 hold 期）
    bool holding = false;     // true = 目标已丢，靠 hold 撑着
    bool clamped = false;     // 本帧瞄准点被赛道边沿夹住了（"压不过去"）
    int observed = 0;         // 本帧 decided 的候选个数（调试用）
    int obs_age_ms = 0;       // 本帧所用观测的年龄（处理时刻 − 观测时刻），调试用
    // v2.8：目标已越过 commit_row，"选哪张牌"已定案，之后只跟位置不改判
    bool committed = false;
    int commit_digit = 0;     // 定案时选定的数字；0 = 当时锁的是"读不出"
    int commit_y = 0;         // 定案发生时的行号（调试：确认是不是 160 附近锁的）
    std::int64_t last_seen_ms = 0;   // 目标最后一次被"真正看到"的观测时刻（不是处理时刻）
};

class DigitTarget {
public:
    // 每帧调一次。obs 为本帧全部识别结果（含未判定的）。
    //
    // 两个时刻必须分开传：
    //   obs_stamp_ms = 这批观测是"哪一帧采的"（识别在 worker 线程里跑，会滞后）
    //   now_ms       = 现在（本帧处理时刻）
    // last_seen_ms 记的是 obs_stamp_ms，所以 hold_ms 量的是"目标真的多久没被看见"。
    // 若记成 now_ms，过期观测每帧都会把它刷新一遍，hold 永不到期，车会一直朝
    // 早已看不见的贴纸压过去。
    void update(const std::vector<DigitObs>& obs, std::int64_t obs_stamp_ms,
                std::int64_t now_ms, const DigitTargetParams& p)
    {
        st_.observed = 0;
        st_.clamped = false;
        const int age_ms = static_cast<int>(now_ms - obs_stamp_ms);
        st_.obs_age_ms = age_ms;

        // ---- 1) 挑出候选：只认已判定的、且标签没超过年龄上限的 ----
        // observed 仍按输入如实计数（它描述的是"识别给了什么"），过期只影响是否采信。
        // v3.1：位置来自当前帧，年龄按**每条观测自己的标签时刻**算（没有就退回批量 stamp）。
        const auto obs_stamp = [&](const DigitObs& o) {
            return o.stamp_ms > 0 ? o.stamp_ms : obs_stamp_ms;
        };

        // ---- 0) v2.8：已定案 —— 只按位置跟住那一张，绝不改判 ----
        // 目标越过 commit_row 之后，"压哪张牌"这件事就不该再变了（否则车到跟前
        // 还在改主意，加上斜坡就是一次二次拐弯）。这段只做两件事：
        //   1) 用本帧最近的观测把位置跟住（位置必须新，不然瞄准会偏到身后）；
        //   2) 标签冻结成定案时的 commit_digit（读不出则冻结成"读不出"）。
        // 找不到 → 落到下面的 hold；hold 到期 reset() 会把 committed 一并清掉，
        // 下一次才允许重新选牌。
        if (st_.committed) {
            constexpr double kCommitTolPx = 60.0;   // 还认作"同一张牌"的位置容差
            const DigitObs* near_obs = nullptr;
            double best_d2 = 0.0;
            for (const DigitObs& o : obs) {
                if (!o.decided && !o.unreadable) continue;
                if (now_ms - obs_stamp(o) > p.max_obs_age_ms) continue;
                const double dx = static_cast<double>(o.x - st_.x);
                const double dy = static_cast<double>(o.y - st_.y);
                const double d2 = dx * dx + dy * dy;
                if (d2 > kCommitTolPx * kCommitTolPx) continue;
                if (near_obs == nullptr || d2 < best_d2) {
                    near_obs = &o;
                    best_d2 = d2;
                }
            }
            if (near_obs == nullptr) {
                // 定案后这一帧看不到那张牌：只允许 hold，**绝不重新选牌**。
                // 旧写法从这里直接落到下面的选牌逻辑（第 1 步），会把目标换成画面里
                // 另一张贴纸：committed 还是 1、commit_digit 没变，但 st_.x/st_.y 已经
                // 跑到新牌上，现场表现就是"压完牌车又拐一下"——正是 commit 要消灭的。
                if (now_ms - st_.last_seen_ms <= p.hold_ms) {
                    st_.valid = p.enable;
                    st_.holding = true;
                    return;
                }
                reset();
                st_.obs_age_ms = age_ms;   // reset 清了状态，年龄仍要如实上报
                return;
            }
            st_.raw_x = near_obs->x;
            st_.raw_y = near_obs->y;
            st_.x = static_cast<int>(0.75 * st_.x + 0.25 * near_obs->x);
            st_.y = static_cast<int>(0.75 * st_.y + 0.25 * near_obs->y);
            st_.digit = st_.commit_digit;
            st_.unreadable = (st_.commit_digit == 0);
            st_.valid = p.enable;
            st_.holding = false;
            st_.last_seen_ms = obs_stamp(*near_obs);
            return;
        }

        // ---- 1) 挑出候选：只认已判定的、且标签没超过年龄上限的 ----
        const DigitObs* best = nullptr;
        for (const DigitObs& o : obs) {
            if (!o.decided || o.digit < 1) continue;
            ++st_.observed;
            if (now_ms - obs_stamp(o) <= p.max_obs_age_ms &&
                (best == nullptr || better(o, *best))) {
                best = &o;
            }
        }

        // ---- 1b) 没有任何"认出来的"牌时，退而求其次去压"读不出"的牌 ----
        // 优先级严格最低：只有 best == nullptr（没有任何 decided 候选，含最小数字 1）才走这里。
        // 绝不为了它放弃认得出的数字，所以不会伤害"压大数字"的策略。
        const DigitObs* best_u = nullptr;
        if (best == nullptr) {
            for (const DigitObs& o : obs) {
                if (!o.unreadable) continue;
                if (now_ms - obs_stamp(o) > p.max_obs_age_ms) continue;
                if (best_u == nullptr || better_unreadable(o, *best_u, st_)) best_u = &o;
            }
        }

        if (best != nullptr) {
            const bool same = (st_.digit != 0 && best->digit == st_.digit);
            // 改判要么"同数字"，要么新候选领先够多；否则维持原目标（如果在候选里）
            const DigitObs* keep = nullptr;
            if (!same && st_.digit != 0) {
                for (const DigitObs& o : obs) {
                    if (!o.decided || o.digit != st_.digit) continue;
                    if (now_ms - obs_stamp(o) > p.max_obs_age_ms) continue;
                    keep = &o;
                    break;
                }
                if (keep != nullptr && best->digit < st_.digit + p.switch_hysteresis) {
                    best = keep;   // 新候选没领先够，继续跟原来那个
                }
            }
            // ---- 2) 位置低通（抑制逐帧抖动）----
            st_.raw_x = best->x;
            st_.raw_y = best->y;
            if (st_.digit == 0 || st_.x == 0) {
                st_.x = best->x;
                st_.y = best->y;
            } else {
                st_.x = static_cast<int>(0.75 * st_.x + 0.25 * best->x);
                st_.y = static_cast<int>(0.75 * st_.y + 0.25 * best->y);
            }
            st_.digit = best->digit;
            st_.unreadable = false;                // 认出来了，就不再是"读不出"目标
            st_.valid = p.enable;
            st_.holding = false;
            st_.last_seen_ms = obs_stamp(*best);   // ← 标签的观测时刻，不是 now_ms
            try_commit(p);                         // v2.8：走到锁定行就定案
            return;
        }

        // ---- 1c) 没有认得出的牌，但有一张读不出的：跟它 ----
        // 位置低通 / valid / last_seen 的语义和上面完全一致，只是 digit 恒为 0。
        if (best_u != nullptr) {
            st_.raw_x = best_u->x;
            st_.raw_y = best_u->y;
            if (st_.digit == 0 && !st_.unreadable) {
                st_.x = best_u->x;
                st_.y = best_u->y;
            } else {
                st_.x = static_cast<int>(0.75 * st_.x + 0.25 * best_u->x);
                st_.y = static_cast<int>(0.75 * st_.y + 0.25 * best_u->y);
            }
            st_.digit = 0;
            st_.unreadable = true;
            st_.valid = p.enable;
            st_.holding = false;
            st_.last_seen_ms = obs_stamp(*best_u);
            try_commit(p);                         // v2.8：读不出的牌也能定案（照样去压）
            return;
        }

        // ---- 3) 没有可用候选（没识别到 / 观测过期）：hold 一段，再彻底放弃 ----
        // 读不出的目标也要能 hold，否则每帧漏检就丢一次、车会一顿一顿地摆。
        if ((st_.digit != 0 || st_.unreadable) &&
            now_ms - st_.last_seen_ms <= p.hold_ms) {
            st_.valid = p.enable;
            st_.holding = true;
        } else {
            reset();
            st_.obs_age_ms = age_ms;   // reset 清了状态，年龄仍要如实上报
        }
    }

    // 目标瞄准点（像素，右为正）。
    // lane_l / lane_r：目标所在行的可行驶区间左右边界。
    // 返回 false 表示不瞄准（没目标 / 开关关 / 该行路太窄）。
    bool aim(int lane_l, int lane_r, const DigitTargetParams& p, int& out_x)
    {
        if (!st_.valid || !p.enable) return false;
        // 读不出的牌 digit 恒为 0，但依然要瞄准（v3.2 恢复）
        if (st_.digit == 0 && !st_.unreadable) return false;
        // 夹在该行的可行驶区间内（不压边缘就靠这一句）
        const int lo = lane_l + p.edge_margin;
        const int hi = lane_r - p.edge_margin;
        if (hi < lo) return false;                       // 该行路太窄，不跟
        const int clamped = std::clamp(st_.x, lo, hi);
        st_.clamped = clamped != st_.x;                  // 目标越界 -> "压不过去"
        out_x = clamped;
        return true;
    }

    const DigitTargetState& state() const { return st_; }
    void reset() { st_ = DigitTargetState{}; }

private:
    // v2.8：目标越过锁定行就"定案" —— 记录当时选的数字（读不出记 0）。
    // 之后 update() 走"已定案"分支，只跟位置不改判；目标丢了 hold 到期 reset() 才解锁。
    void try_commit(const DigitTargetParams& p)
    {
        if (st_.committed || p.commit_row <= 0) return;
        if (st_.y < p.commit_row) return;
        st_.committed = true;
        st_.commit_digit = st_.unreadable ? 0 : st_.digit;
        st_.commit_y = st_.y;
    }

    // 数字大的优先；一样大选更近的（框大）
    static bool better(const DigitObs& a, const DigitObs& b)
    {
        if (a.digit != b.digit) return a.digit > b.digit;
        const int area_a = a.w * a.h;
        const int area_b = b.w * b.h;
        if (area_a != area_b) return area_a > area_b;
        return a.prob > b.prob;
    }

    // "读不出"的目标之间怎么选：都读不出，就没有"数字大小"可比 ——
    // 已经在跟一张时优先**保住离它最近的那张**（否则两张贴纸挨着时会逐帧来回换，
    // 车会左右摆），否则选最近的（框最大）。
    static bool better_unreadable(const DigitObs& a, const DigitObs& b,
                                  const DigitTargetState& st)
    {
        if (st.unreadable) {
            const long dxa = static_cast<long>(a.x) - st.x;
            const long dya = static_cast<long>(a.y) - st.y;
            const long dxb = static_cast<long>(b.x) - st.x;
            const long dyb = static_cast<long>(b.y) - st.y;
            const long da = dxa * dxa + dya * dya;
            const long db = dxb * dxb + dyb * dyb;
            if (da != db) return da < db;
        }
        return a.w * a.h > b.w * b.h;
    }

    DigitTargetState st_;
};

}  // namespace trackmsg
