#pragma once
// turn_class.hpp — 转弯类型识别（只判「直角 / 大弯道」，岔道地图 + 编码里程双门控）
//
// 现场口径（2026-11-30 晚，最终定稿）：
//   ① **只在岔道地图里判**：地图状态机判出 map=岔道（`roundabout` 的 kFork）之后才允许；
//      判成圆环的那一场整块不判（可以用 turn_require_fork=0 解除这个限制）。
//   ② **编码里程到 L1 才解锁**：起点里程（发车后速度达标点起算的左右轮平均脉冲，
//      就是 /state.stop.enc、和最终停车 70000 同一把尺子）≥ `unlock_pulses`（默认 31000）。
//      为什么不用状态机的 d1：岔道一判出状态机就 DONE，d1 冻结在 ~8000，永远到不了 31000。
//   ③ 解锁之后才累计：Δs（脉冲）、Δψ（航向增量），R = Δs/Δψ（脉冲/度）。
//   ④ **只报两类**：
//         |Δψ| ∈ [70°, 115°]  → 直角
//         |Δψ| ≥ 145°         → 大弯道
//      其余（缓弯、S 弯、直道）一律不报，显示保持"待判"。
//
// 解锁那一帧只做一件事：**把基准（L1'/ψ1'）锁到当前帧**。解锁前每帧都把基准往前拖，
// 所以第一段一定是从"解锁点"开始算的；解锁时如果车正在拐弯中间，那半个弯自然被丢掉。
//
// 时间/里程口径：
//   Δs 用脉冲（int32 上电累积，按 uint32 减）；Δψ 用航向 ±180 回绕差或陀螺积分。
//   R 的单位是"脉冲/度"，不需要标定脉冲/米；标好 K 之后 R/K 就是米。
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace trackmsg {

enum class TurnKind : std::uint8_t {
    kUnknown = 0,     // 还没结算 / 不报
    kRightAngle = 2,  // 直角（≈90°，只这一类会被报告）
    kBigCurve = 4,    // 大弯道（≥145°，只这一类会被报告）
    // 下面两个只在内部用来"重锁基准"，不对外报告
    kStraight = 1,
    kSShape = 5,
};

inline bool turn_kind_reportable(TurnKind kind)
{
    return kind == TurnKind::kRightAngle || kind == TurnKind::kBigCurve;
}

// /state 与日志用：和上位机显示一一对应
inline const char* turn_kind_name(TurnKind kind)
{
    switch (kind) {
        case TurnKind::kRightAngle: return "right_angle";
        case TurnKind::kBigCurve: return "big_curve";
        case TurnKind::kStraight: return "straight";
        case TurnKind::kSShape: return "s_shape";
        default: return "unknown";
    }
}

inline const char* turn_kind_cn(TurnKind kind)
{
    switch (kind) {
        case TurnKind::kRightAngle: return "直角";
        case TurnKind::kBigCurve: return "大弯道";
        case TurnKind::kStraight: return "直道";
        case TurnKind::kSShape: return "S弯";
        default: return "未定";
    }
}

// 地图类型（和 roundabout::MapKind 对齐：0 unknown / 1 circle / 2 fork）
constexpr int kMapUnknown = 0;
constexpr int kMapCircle = 1;
constexpr int kMapFork = 2;

struct TurnClassParams {
    bool enable = true;
    // ---- 双重门控（2026-12-01 放宽）----
    bool require_fork = true;        // true = 只有 map=岔道 才判；false = 不看地图
    double unlock_pulses = 12000.0;  // 起点里程到它才解锁（0 = 起步就解锁）；旧 31000 太晚
    // ---- 航向口径 ----
    int yaw_source = 0;               // 0=遥测 yaw 帧间差，1=陀螺 z 积分
    double min_speed = 0.05;          // 低于它认为车没动：不累计，顺手重锁基准（防漂移）
    double yaw_deadband_deg = 0.10;   // 每帧增量小于它当 0（旧 0.15 会把缓弯当噪声吞掉）
    double yaw_jump_max_deg = 16.0;   // 单帧跳变超过它 = 坏帧，丢弃（旧 12 太紧，正常弯也丢）
    double step_max_deg = 10.0;        // 正常帧单帧增量钳位
    // ---- 分段 ----
    int release_frames = 5;                 // 连续几帧"没在转"算回正（旧 8，太慢）
    double release_ds_pulses = 200.0;       // 回正判据里"至少走过多少脉冲"（旧 400，≈4cm）
    double release_rate_deg_per_s = 8.0;    // |ω| 低于它算"没在转"（旧 6）
    double min_ds_pulses = 100.0;           // 段结算最小里程（旧 150）
    double min_dpsi_deg = 15.0;             // 段结算最小转角（旧 20）
    double straight_min_ds_pulses = 600.0;  // 判"直道"（只为重锁）至少走多少脉冲（旧 1000）
    double straight_max_deg = 25.0;         // 段内 |Δψ| 小于它 = 直道（只内部用，不报告；旧 18）
    // ---- 只判两类：**两段角度范围，全部可配**（不写死任何角度）----
    // 直角：净转角落在 [right_angle_min_deg, right_angle_max_deg]
    // 大弯道：净转角落在 [big_curve_min_deg, big_curve_max_deg]
    // 不在任何一段里 → 不报。两段重叠时**先判直角**。
    // （2026-12-01 放宽：直角 50~125°，大弯 ≥125°；旧 70~110 / 145 太紧）
    double right_angle_min_deg = 50.0;
    double right_angle_max_deg = 125.0;
    double big_curve_min_deg = 125.0;
    double big_curve_max_deg = 400.0;
    // S 弯保护：绝对转角 ≥ ratio × 净转角（净转角≈0 的蛇形不能报成直角）
    // 旧 1.4 太严，稍微一点左右摆动就被吞；放到 2.0 让 S 弯真的发生才拦。
    double s_ratio = 2.0;
    // 提前结算：转角超过它就不等回正
    double early_deg = 180.0;
    int confirm_frames = 2;           // 结算后连续几帧同结论才改报告值（旧 3）
    int hold_frames = 90;            // 结算后保持显示帧数（旧 45 ≈ 1.5s；≈3s 现场看得清）
};

struct TurnClassInput {
    double speed = 0.0;
    std::int32_t pulse_l = 0;
    std::int32_t pulse_r = 0;
    double yaw_deg = 0.0;
    double gyro_dps = 0.0;
    double dt_s = 1.0 / 30.0;
    // 门控用：地图类型（0/1/2）+ 起点里程（脉冲）
    int map_kind = kMapUnknown;
    double mileage_pulses = 0.0;
};

struct TurnClassState {
    TurnKind kind = TurnKind::kUnknown;   // 对外报告（只可能是 直角 / 大弯道 / 未定）
    bool unlocked = false;                // 双门控是否已放行
    bool map_ok = false;                  // 地图条件（require_fork=0 时恒 true）
    bool mile_ok = false;                 // 里程条件
    double mileage = 0.0;                 // 本帧起点里程（脉冲）
    bool in_turn = false;                 // 正在累计某一段
    double dpsi_deg = 0.0;                // 本段净转角（带符号，右正）
    double abs_dpsi_deg = 0.0;            // 本段绝对转角累计（S 弯识别用）
    double ds_pulses = 0.0;               // 本段里程（脉冲）
    double r_pulse = 0.0;                 // 本段 R（脉冲/度）
    int flips = 0;                        // 曲率符号翻转次数
    int frames = 0;
    int hold_left = 0;
    std::int32_t l1 = 0;                  // 本段基准脉冲（解锁/重锁那一刻）
    std::int32_t r1 = 0;
    double yaw1 = 0.0;                    // 本段基准航向
    double last_step_deg = 0.0;
    int glitch_frames = 0;
};

inline double turn_wrap_deg(double deg)
{
    deg = std::fmod(deg, 360.0);
    if (deg > 180.0) deg -= 360.0;
    if (deg <= -180.0) deg += 360.0;
    return deg;
}

// int32 脉冲回绕安全的差值（下位机上电累积，跑久了会溢出）
inline double turn_pulse_delta(std::int32_t now, std::int32_t base)
{
    return static_cast<double>(static_cast<std::int32_t>(
        static_cast<std::uint32_t>(now) - static_cast<std::uint32_t>(base)));
}

class TurnClasser {
  public:
    const TurnClassState& state() const { return st_; }

    // 上一段结算结果（日志用）
    struct Segment {
        TurnKind kind = TurnKind::kUnknown;
        double dpsi_deg = 0.0;
        double abs_dpsi_deg = 0.0;
        double ds_pulses = 0.0;
        double ds_turn_pulses = 0.0;
        double r_pulse = 0.0;
        int flips = 0;
        int frames = 0;
        double mileage = 0.0;      // 结算时的起点里程
    };
    const Segment& last_segment() const { return last_; }

    void reset() { *this = TurnClasser(); }

    // 每帧调一次。没解锁之前只更新门控状态、把基准往前拖，不累计。
    void update(const TurnClassInput& in, const TurnClassParams& p)
    {
        if (!p.enable) {
            reset();
            return;
        }
        st_.mileage = in.mileage_pulses;
        st_.map_ok = (!p.require_fork) || (in.map_kind == kMapFork);
        st_.mile_ok = in.mileage_pulses >= std::max(0.0, p.unlock_pulses);

        if (st_.hold_left > 0) {
            --st_.hold_left;
            if (st_.hold_left == 0) st_.kind = TurnKind::kUnknown;   // 保持期结束 → 回到"待判"
        }

        // ---- 未解锁：只拖基准，不累计 ----
        if (!st_.unlocked) {
            drag_baseline(in);
            clear_segment();
            if (!(st_.map_ok && st_.mile_ok)) return;
            st_.unlocked = true;
            st_.kind = TurnKind::kUnknown;
            return;   // 解锁这一帧就用它当基准，不参与累计
        }

        // ---- 车没动：不累计，同时把基准往前拖（防静止漂移） ----
        if (std::fabs(in.speed) < p.min_speed) {
            drag_baseline(in);
            return;
        }

        const double dt = std::max(1e-3, in.dt_s);
        double step = 0.0;
        if (p.yaw_source != 0) {
            step = in.gyro_dps * dt;
        } else {
            step = turn_wrap_deg(in.yaw_deg - prev_yaw_);
        }
        prev_yaw_ = in.yaw_deg;

        if (std::fabs(step) > std::max(0.1, p.yaw_jump_max_deg)) {
            ++st_.glitch_frames;
            st_.last_step_deg = 0.0;
            prev_step_ = 0.0;
            return;
        }
        if (std::fabs(step) < p.yaw_deadband_deg) step = 0.0;
        step = std::clamp(step, -std::max(0.1, p.step_max_deg), std::max(0.1, p.step_max_deg));
        st_.last_step_deg = step;

        const double dl = turn_pulse_delta(in.pulse_l, st_.l1);
        const double dr = turn_pulse_delta(in.pulse_r, st_.r1);
        const double ds_now = 0.5 * (dl + dr);
        const double ds_step = ds_now - st_.ds_pulses;
        st_.ds_pulses = ds_now;

        if (step != 0.0) {
            if (prev_step_ != 0.0 && ((step > 0.0) != (prev_step_ > 0.0))) ++st_.flips;
            prev_step_ = step;
            st_.dpsi_deg += step;
            st_.abs_dpsi_deg += std::fabs(step);
            st_.in_turn = true;
            ++st_.frames;
            ds_turn_end_ = st_.ds_pulses;
            idle_frames_ = 0;
            idle_ds_ = 0.0;
        } else {
            ++idle_frames_;
            idle_ds_ += std::max(0.0, ds_step);
            prev_step_ = 0.0;
        }

        if (std::fabs(st_.dpsi_deg) > 0.5) {
            st_.r_pulse = ds_turn_end_ / std::fabs(st_.dpsi_deg);
        }

        const double rate = std::fabs(step) / dt;
        const bool early = std::fabs(st_.dpsi_deg) >= std::max(30.0, p.early_deg);
        const bool released = idle_frames_ >= std::max(1, p.release_frames) &&
                              idle_ds_ >= std::max(0.0, p.release_ds_pulses) &&
                              rate < std::max(0.1, p.release_rate_deg_per_s);
        if (!early && !released) return;

        const double net = std::fabs(st_.dpsi_deg);
        const TurnKind decided = classify(p, net);
        const double mag = (decided == TurnKind::kSShape) ? st_.abs_dpsi_deg : net;
        const bool enough =
            st_.ds_pulses >= std::max(0.0, p.min_ds_pulses) &&
            (decided == TurnKind::kStraight || mag >= std::max(0.0, p.min_dpsi_deg));
        if (!enough && !early) {
            // 直道：继续攒（不重锁，否则里程清零永远攒不到 straight_min）
            if (decided == TurnKind::kStraight) return;
            rearm(in);
            return;
        }
        if (decided == TurnKind::kStraight &&
            st_.ds_pulses < std::max(0.0, p.straight_min_ds_pulses)) {
            return;
        }
        if (!enough) {   // early 但里程/角度不够（理论上不会走到）
            rearm(in);
            return;
        }

        // ---- 只报两类：其它（直道 / S 弯 / 落在空档的角度）只重锁基准，不报告 ----
        if (!turn_kind_reportable(decided)) {
            rearm(in);
            return;
        }
        if (decided == pending_) {
            ++confirm_run_;
        } else {
            pending_ = decided;
            confirm_run_ = 1;
        }
        if (confirm_run_ < std::max(1, p.confirm_frames)) return;

        st_.kind = decided;
        st_.hold_left = std::max(0, p.hold_frames);
        st_.in_turn = false;
        rearm(in);
        st_.kind = decided;   // rearm 不清报告值
    }

  private:
    TurnKind classify(const TurnClassParams& p, double net_deg) const
    {
        // S 弯先判：左右各拐、绝对转角远大于净转角（这种不能报成直角/大弯道）
        if (st_.flips >= 1 && st_.abs_dpsi_deg >= std::max(0.0, p.s_ratio) * net_deg) {
            return TurnKind::kSShape;
        }
        if (net_deg < std::max(0.0, p.straight_max_deg)) return TurnKind::kStraight;
        // 两段**范围**判定（上下限都是参数，写死的是 0 只有"负数当 0"这种保护）
        const double angle_lo = std::max(0.0, p.right_angle_min_deg);
        const double angle_hi = std::max(angle_lo, p.right_angle_max_deg);
        if (net_deg >= angle_lo && net_deg <= angle_hi) return TurnKind::kRightAngle;
        const double curve_lo = std::max(0.0, p.big_curve_min_deg);
        const double curve_hi = std::max(curve_lo, p.big_curve_max_deg);
        if (net_deg >= curve_lo && net_deg <= curve_hi) return TurnKind::kBigCurve;
        return TurnKind::kUnknown;   // 两段范围之外 → 不报
    }

    void drag_baseline(const TurnClassInput& in)
    {
        st_.l1 = in.pulse_l;
        st_.r1 = in.pulse_r;
        st_.yaw1 = in.yaw_deg;
        prev_yaw_ = in.yaw_deg;
    }

    void clear_segment()
    {
        st_.dpsi_deg = 0.0;
        st_.abs_dpsi_deg = 0.0;
        st_.ds_pulses = 0.0;
        st_.r_pulse = 0.0;
        st_.flips = 0;
        st_.frames = 0;
        st_.in_turn = false;
        st_.last_step_deg = 0.0;
        ds_turn_end_ = 0.0;
        prev_step_ = 0.0;
        idle_frames_ = 0;
        idle_ds_ = 0.0;
        confirm_run_ = 0;
        pending_ = TurnKind::kUnknown;
    }

    // 基准平移（段结束/解锁）：L1/ψ1 锁到当前帧，清段内统计（报告值保留）
    void rearm(const TurnClassInput& in)
    {
        last_.kind = st_.kind;
        last_.dpsi_deg = st_.dpsi_deg;
        last_.abs_dpsi_deg = st_.abs_dpsi_deg;
        last_.ds_pulses = st_.ds_pulses;
        last_.ds_turn_pulses = ds_turn_end_;
        last_.r_pulse = st_.r_pulse;
        last_.flips = st_.flips;
        last_.frames = st_.frames;
        last_.mileage = st_.mileage;
        drag_baseline(in);
        clear_segment();
    }

    TurnClassState st_;
    Segment last_;
    double prev_yaw_ = 0.0;
    double prev_step_ = 0.0;
    double ds_turn_end_ = 0.0;
    int idle_frames_ = 0;
    double idle_ds_ = 0.0;
    int confirm_run_ = 0;
    TurnKind pending_ = TurnKind::kUnknown;
};

}   // namespace trackmsg
