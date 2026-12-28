// ============================================================================
//  环岛 / 岔道 地图状态机（纯逻辑，无 OpenCV / ROS 依赖，可单测）
//
//  流程（窗口 1 是分岔点）：
//
//    WAIT ──|speed|≥V* 连续 N 帧──▶ WINDOW1 ──d1∈[D1min,D1max] 且 左+右拐点──▶ ROUND1
//                                      │                                          │
//                                      └─d1>D1max 仍不满足──▶ DONE（map=岔道）    └─累计角度变化≥Y1──▶ WINDOW2
//                                                                                    │
//                                              ┌─d2∈[D2min,D2max] 且 左拐点──────────┘
//                                              ▼
//                                            ROUND2 ──累计角度变化≥Y2──▶ DONE（map=圆环）
//                                              └─d2>D2max 仍无左拐点──▶ DONE（判失败）
//
//  距离默认按「本窗口基线」的左右轮平均增量：窗口 1 从速度达标点起算，窗口 2 从环岛 1
//  退出点重新起算（d2_from_start=1 则两窗都从速度达标点累计）。
//  角度 = 逐帧解回绕后按「变化幅度 |Δ|」累加（单调增、不回落，见 accumulate_yaw_checked）。
//
//  环岛 1 / 环岛 2 用**同一套条件**：
//    · 退出判据是角度（默认 120°）；编码器 ring_pulses_max 只是最终保护（角度一直不到时
//      强制退段）；
//    · 工作边在环中间（累计角到 80°）按当时实际在用的边锁定（-1 左 / +1 右）——
//      那个位置正常只剩一条边可用（单边），哪侧在用就锁哪侧；不用数字决策方向；
//    · 角度条件一到（而不是兜底退出）退段后，开头 single_frames 帧（默认 21 ≈ 700ms
//      @30fps）用工作边单边循迹：环岛 1 退到 WINDOW2，环岛 2 退到 DONE（DONE 里仍把
//      窗口跑完）。
//      single_side = 退段后强制单边的方向（-1 左单边 / +1 右单边 / 0 双边）
//  单边期间另一侧按车道宽推出来算中线；窗口走完自动回双边。
//  上位机 HUD 第三行显示「当前实际在用的边」：左单边 / 右单边 / 双边。
// ============================================================================
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace roundabout {

enum class State {
    kWaitStart = 0,   // 等速度起来
    kWindow1 = 1,     // 窗口 1：判圆环 / 岔道
    kRound1 = 2,      // 环岛 1：累计偏航 Y1
    kWindow2 = 3,     // 窗口 2：等左侧拐点（仅圆环路径）
    kRound2 = 4,      // 环岛 2：累计偏航 Y2
    kDone = 5,        // 结束
};

enum class MapKind {
    kUnknown = 0,
    kCircle = 1,
    kFork = 2,
};

enum class DoneReason {
    kNone = 0,
    kFork = 1,          // 窗口 1 判为岔道
    kRoundabout = 2,    // 圆环两段走完
    kWindowMissed = 3,  // 圆环路径窗口 2 走完仍无左拐点
};

inline const char* state_name(State s) {
    switch (s) {
        case State::kWaitStart: return "wait";
        case State::kWindow1: return "window1";
        case State::kRound1: return "round1";
        case State::kWindow2: return "window2";
        case State::kRound2: return "round2";
        case State::kDone: return "done";
    }
    return "?";
}

inline const char* map_name(MapKind m) {
    switch (m) {
        case MapKind::kUnknown: return "unknown";
        case MapKind::kCircle: return "circle";
        case MapKind::kFork: return "fork";
    }
    return "?";
}

inline const char* reason_name(DoneReason r) {
    switch (r) {
        case DoneReason::kNone: return "none";
        case DoneReason::kFork: return "fork";
        case DoneReason::kRoundabout: return "roundabout";
        case DoneReason::kWindowMissed: return "window_missed";
    }
    return "?";
}

inline double wrap_deg(double deg) {
    deg = std::fmod(deg, 360.0);
    if (deg > 180.0) deg -= 360.0;
    if (deg <= -180.0) deg += 360.0;
    return deg;
}

// int32 脉冲回绕安全的差值（下位机上电累积，跑久了会溢出）
inline double pulse_delta(std::int32_t now, std::int32_t base) {
    return static_cast<double>(static_cast<std::int32_t>(
        static_cast<std::uint32_t>(now) - static_cast<std::uint32_t>(base)));
}

// 一侧拐点的门限：sign +1 只认正角、-1 只认负角、0 不看方向；
// min/max 是**幅度**（度），例如左线拐点 turn ∈ [+45°, +60°] → {+1, 45, 60}。
struct TurnRule {
    int sign = 0;
    double min_deg = 12.0;
    double max_deg = 180.0;
};

inline bool turn_ok(double turn_deg, const TurnRule& rule) {
    if (rule.sign > 0 && turn_deg < 0.0) return false;
    if (rule.sign < 0 && turn_deg > 0.0) return false;
    const double mag = std::fabs(turn_deg);
    return mag >= rule.min_deg && mag <= rule.max_deg;
}

struct Config {
    int enable = 1;

    // 启动判定：下位机 speed 是 ±100 归一化
    double start_speed = 4.0;
    int start_frames = 3;

    // 窗口 1（判圆环/岔道）：脉冲，左右轮平均增量（从速度达标点起算）
    double d1_min_pulses = 2500.0;
    double d1_max_pulses = 8000.0;

    // 窗口 2（仅圆环路径）
    double d2_min_pulses = 45000.0;
    double d2_max_pulses = 65000.0;
    int d2_from_start = 0;   // 0 = 从环岛 1 退出点重新起算；1 = 从速度达标点累计

    // 拐点门限：窗口 1 左右都要求，窗口 2 只要求左侧
    TurnRule turn1_left{+1, 45.0, 60.0};
    TurnRule turn1_right{-1, 42.0, 60.0};
    TurnRule turn2_left{+1, 45.0, 60.0};

    // 拐点需要连续有效多少帧才置位（置位后在当前窗口内保持）
    int corner_hold_frames = 2;

    // 角度退出门限（累计「变化幅度」，单调增，见 accumulate_yaw_checked）
    // 环岛 1 / 环岛 2 用**同一套条件**：累计到 120° 退段。
    double yaw1_deg = 120.0;
    double yaw2_deg = 120.0;

    // 退段后的「单边循迹」窗口：用工作边单边走，另一侧按车道宽推出来算中线。
    // 21 帧 ≈ 700ms @30fps。环岛 1 退出（进窗口 2）和环岛 2 退出（DONE）都做。
    int single_frames = 21;

    // 工作边（进环选择的那条边）判定：**环中间实测**。
    // 累计角达到 work_side_angle_deg（默认 80°）时，环里正常只剩一条边在用（单边），
    // 哪一侧在用就锁哪一侧；环岛 1 / 环岛 2 各自锁自己的，不用数字决策方向。
    double work_side_angle_deg = 80.0;

    // 单帧偏航跳变的上限：超过就**钳到**这个值（不是丢弃，见 accumulate_yaw 的注释）。
    // 60° 只用来挡"读数千百级尖峰"，真实转弯每帧 1~3°。
    double yaw_step_max_deg = 60.0;
    // 小于这个角度的变化当噪声不计（停车抖动、读数末位跳）。
    // 注意：累加 |Δ| 时它也是"慢速变化会不会被吞掉"的闸门——现场读数涨得慢（每帧 <0.5°）
    // 就调小（/set?round_yaw_deadband=0.2），静止时累计值自己往上爬就调大。
    double yaw_deadband_deg = 0.5;
    // 累计偏航超过门限后，还要连续满足这么多帧才退段（防止岔道口被拐一下瞬间冲高）
    int yaw_confirm_frames = 3;
    // 增量合理性：单帧增量超过它判为异常帧，不计入累积（正常转弯 1~3°/帧）
    double yaw_jump_max_deg = 10.0;
    // 累积到门限必须至少由这么多"合格增量帧"堆出来（防止两三帧尖峰凑够 120°）
    int yaw_min_frames = 10;
    // 圈内编码器兜底：进环后左右轮平均里程超过它就强制退段（yaw 不涨时不至于卡死）
    int ring_pulses_max = 20000;
    // 偏航来源：0 = 遥测 yaw 的帧间差（yaw 是"上电置零的航向"时用这个）；
    //           1 = 陀螺 z 轴角速度积分（下位机 0x10 的 yaw 其实是偏差角/不可用时用这个）
    int yaw_source = 0;
};

struct Input {
    double speed = 0.0;         // ±100 归一化
    std::int32_t pulse_l = 0;   // 下位机上电累积脉冲
    std::int32_t pulse_r = 0;
    double yaw_deg = 0.0;       // 上电置零相对角，±180 回绕
    double gyro_dps = 0.0;      // z 轴角速度（度/秒），yaw_source=1 时用它积分
    double dt_s = 0.0;          // 本帧时间步（秒），陀螺积分用；<=0 时按 1/30 兜底

    bool left_valid = false;    // 左侧拐点
    double left_turn_deg = 0.0;
    bool right_valid = false;   // 右侧拐点
    double right_turn_deg = 0.0;

    // 工作边判定用（capture_cv 每帧给）：
    bool left_edge_used = false;    // 本帧中线实际用了左边线
    bool right_edge_used = false;   // 本帧中线实际用了右边线
};

struct Output {
    State state = State::kWaitStart;
    MapKind map = MapKind::kUnknown;
    DoneReason reason = DoneReason::kNone;

    double d1_pulses = 0.0;     // 窗口 1 已累积距离（岔道后冻结）
    double d2_pulses = 0.0;     // 窗口 2 已累积距离
    double yaw1_deg = 0.0;      // 环岛 1 已累计角度变化量（单调增，不回落）
    double yaw2_deg = 0.0;      // 环岛 2 已累计角度变化量
    double ring_pulses = 0.0;   // 本段（环岛1/环岛2）已走里程（脉冲），到 ring_pulses_max 强制退段
    int yaw_good_frames = 0;    // 本段被判为合格的偏航增量帧数（够 yaw_min_frames 才认累积值）
    bool ring_guard_hit = false;  // 本段是不是被编码器兜底顶出去的（调试/日志用）

    // 单边循迹（上位机 HUD 要显示）：
    int work_side = 0;          // 进环选择的那条边：-1=左边，+1=右边，0=未定
    int work_side_source = 0;   // 0=未定 1=环中（累计角到 80°）实测锁定
    int single_side = 0;        // 退环后的强制单边：-1=左单边，+1=右单边，0=双边
    int single_frames_left = 0; // 单边窗口还剩几帧（0=已回双边）

    int start_frames = 0;       // 启动判定已连续满足的帧数
    bool left_latched = false;  // 窗口 1 内左侧拐点已确认
    bool right_latched = false; // 窗口 1 内右侧拐点已确认
};

class StateMachine {
public:
    StateMachine() = default;
    explicit StateMachine(const Config& cfg) : cfg_(cfg) {}

    void set_config(const Config& cfg) { cfg_ = cfg; }
    const Config& config() const { return cfg_; }

    // 回到等待启动：下次速度满足会重新锁存脉冲/偏航基线
    void reset() {
        out_ = Output{};
        yaw_prev_ = 0.0;
        start_l_ = 0;
        start_r_ = 0;
        base_l_ = 0;
        base_r_ = 0;
        left_run_ = 0;
        right_run_ = 0;
        yaw_over_run_ = 0;
    }

    const Output& snapshot() const { return out_; }

    // 每帧调用一次；返回内部状态快照的引用
    const Output& update(const Input& in) {
        if (cfg_.enable == 0) {
            // 关掉就当没跑过：下次打开从"等速度起来"开始
            reset();
            return out_;
        }
        if (out_.state == State::kDone) {
            // 地图状态已结束，但环岛 2 退出时起的单边窗口还要跑完（控制循环继续跑）
            update_done_carry();
            return out_;
        }

        switch (out_.state) {
            case State::kWaitStart: update_wait_start(in); break;
            case State::kWindow1: update_window1(in); break;
            case State::kRound1: update_round1(in); break;
            case State::kWindow2: update_window2(in); break;
            case State::kRound2: update_round2(in); break;
            case State::kDone: break;
        }
        return out_;
    }

private:
    // 拐点连续 hold 帧后置位；置位在当前窗口内保持（"窗口内出现过"语义）
    static void latch_corner(bool valid, double turn_deg, const TurnRule& rule,
                             int hold_frames, int& run, bool& latched) {
        const bool ok = valid && turn_ok(turn_deg, rule);
        run = ok ? run + 1 : 0;
        if (run >= std::max(1, hold_frames)) latched = true;
    }

    // 偏航增量：先做合理性判定，通过才计入累积。返回 false = 本帧增量不可信。
    //
    // 累加口径（2026-11-29 现场定）——「变化幅度」而不是「带符号净和」：
    //   0x10 的 yaw 不是航向。实测进环后是 0° → 环中 30° → 出环回 0° 的三角波：
    //   带符号净和升段 +30、降段 −30，出环时正好抵消回 0，永远达不到 120° 门限，
    //   而现场物理上已经转了 120° 以上。改成累加 |Δ|：
    //   升段 30 + 降段 30 = 60（单调增、不回落），才能当"环内进度"用；
    //   门限 Y1/Y2 按现场这个累计值重新标定即可（到出环那一点实测多大就设多大）。
    //   陀螺口径（yaw_source=1）本来就是真航向增量，仍按带符号积分（见下）。
    //
    // 另外几张过滤网（防止尖峰/抖动把累计值灌爆）：
    //   1) 单帧增量 > yaw_jump_max_deg 判异常帧：不计入（prev 照常更新，否则下一帧会
    //      以尖峰为基准连着算）；
    //   2) 正常帧按 yaw_step_max_deg 兜底钳位（防止 20° 级抖动一点点堆上去）；
    //   3) 累积到门限还必须由 yaw_min_frames 个合格帧堆出来（"两帧凑够 120°"不算数）；
    //   4) 连续 3 帧异常 → 交给编码器兜底，别指望 yaw 了。
    bool accumulate_yaw_checked(const Input& in, double& accum) {
        // 取增量：默认用遥测 yaw 的帧间差；yaw_source=1 时用陀螺 z 积分。
        // 现场如果发现下位机 0x10 的 yaw 其实是"偏差角"（原地转车它不动、直道上反而左右晃），
        // 就把 round_yaw_source 改成 1 —— 陀螺积分才是真正的航向增量。
        double step = 0.0;
        if (cfg_.yaw_source != 0) {
            const double dt = (in.dt_s > 1e-4) ? in.dt_s : (1.0 / 30.0);
            step = in.gyro_dps * dt;
            yaw_prev_ = in.yaw_deg;   // 切回 yaw 口径时不会拿旧基准
        } else {
            step = wrap_deg(in.yaw_deg - yaw_prev_);
            yaw_prev_ = in.yaw_deg;
        }
        if (std::fabs(step) < cfg_.yaw_deadband_deg) {
            // 死区帧是"正常帧"：连续异常计数必须清零，否则中间夹着死区也能凑满 3 帧，
            // 注释里的"连续 3 帧异常"就名不副实。
            yaw_glitch_run_ = 0;
            return true;
        }
        if (std::fabs(step) > std::max(0.1, cfg_.yaw_jump_max_deg)) {
            ++yaw_glitch_run_;
            return false;
        }
        yaw_glitch_run_ = 0;
        const double lim = std::max(0.1, cfg_.yaw_step_max_deg);
        const double clamped = std::clamp(step, -lim, lim);
        // yaw 口径：累加变化幅度（单调增）；陀螺口径：真航向增量，带符号积分
        accum += (cfg_.yaw_source != 0) ? clamped : std::fabs(clamped);
        ++out_.yaw_good_frames;
        return true;
    }

    // 本段（环岛1/环岛2）已走里程：进段时锁存左右脉冲基线，取平均增量
    double stage_distance(const Input& in) const {
        return 0.5 * (pulse_delta(in.pulse_l, stage_l_) + pulse_delta(in.pulse_r, stage_r_));
    }

    void enter_stage(const Input& in) {
        stage_l_ = in.pulse_l;
        stage_r_ = in.pulse_r;
        out_.ring_pulses = 0.0;
        out_.yaw_good_frames = 0;
        out_.ring_guard_hit = false;
        yaw_glitch_run_ = 0;
        yaw_over_run_ = 0;
    }

    void latch_start_base(const Input& in) {
        start_l_ = in.pulse_l;
        start_r_ = in.pulse_r;
        base_l_ = start_l_;
        base_r_ = start_r_;
    }

    double distance_from_base(const Input& in) const {
        return 0.5 * (pulse_delta(in.pulse_l, base_l_) + pulse_delta(in.pulse_r, base_r_));
    }

    void update_wait_start(const Input& in) {
        if (std::fabs(in.speed) >= cfg_.start_speed) {
            ++out_.start_frames;
        } else {
            out_.start_frames = 0;
        }
        if (out_.start_frames < std::max(1, cfg_.start_frames)) return;

        // 启动：锁存脉冲基线，清偏航，进窗口 1
        latch_start_base(in);
        yaw_prev_ = in.yaw_deg;
        out_.d1_pulses = 0.0;
        out_.d2_pulses = 0.0;
        out_.yaw1_deg = 0.0;
        out_.yaw2_deg = 0.0;
        out_.left_latched = false;
        out_.right_latched = false;
        left_run_ = 0;
        right_run_ = 0;
        out_.work_side = 0;
        out_.work_side_source = 0;
        out_.single_side = 0;
        out_.single_frames_left = 0;
        out_.state = State::kWindow1;
    }

    void update_window1(const Input& in) {
        out_.d1_pulses = distance_from_base(in);
        latch_corner(in.left_valid, in.left_turn_deg, cfg_.turn1_left,
                     cfg_.corner_hold_frames, left_run_, out_.left_latched);
        latch_corner(in.right_valid, in.right_turn_deg, cfg_.turn1_right,
                     cfg_.corner_hold_frames, right_run_, out_.right_latched);

        const bool in_window = out_.d1_pulses >= cfg_.d1_min_pulses &&
                               out_.d1_pulses <= cfg_.d1_max_pulses;
        if (in_window && out_.left_latched && out_.right_latched) {
            out_.map = MapKind::kCircle;
            out_.state = State::kRound1;
            yaw_prev_ = in.yaw_deg;  // 进环瞬间的偏航作基线
            out_.yaw1_deg = 0.0;
            // 工作边（单边选择）不在这里定：等环中间（累计角到 work_side_angle_deg）
            // 按当时实际在用的边实测锁定。
            out_.work_side = 0;
            out_.work_side_source = 0;
            out_.single_side = 0;    // 环内还是双边，退环后的单边窗口才切
            out_.single_frames_left = 0;
            enter_stage(in);         // 圈内里程基线 + 合格帧计数清零
            return;
        }
        if (out_.d1_pulses > cfg_.d1_max_pulses) {
            out_.map = MapKind::kFork;
            out_.reason = DoneReason::kFork;
            out_.state = State::kDone;
        }
    }

    // 从环岛 1 退到窗口 2：脉冲基线可选重新起算，并清窗口 2 的拐点锁存。
    // angle_trigger = true 表示是「角度条件到」正常退段：进窗口 2 后先单边循迹
    // single_frames 帧（用进环时锁定的 work_side）；编码器兜底退段不启动单边窗口。
    void enter_window2(const Input& in, bool angle_trigger) {
        if (cfg_.d2_from_start != 0) {
            base_l_ = start_l_;
            base_r_ = start_r_;
        } else {
            base_l_ = in.pulse_l;
            base_r_ = in.pulse_r;
        }
        out_.d2_pulses = 0.0;
        out_.state = State::kWindow2;
        left_run_ = 0;
        out_.left_latched = false;
        if (angle_trigger && cfg_.single_frames > 0 && out_.work_side != 0) {
            out_.single_frames_left = cfg_.single_frames;
            out_.single_side = out_.work_side;   // 这一帧就开始单边
        } else {
            out_.single_frames_left = 0;
            out_.single_side = 0;
        }
    }

    void update_round1(const Input& in) {
        out_.ring_pulses = stage_distance(in);
        // 兜底 1：圈内编码器到顶 → 不管角度涨没涨都强制退段（最终保护，不是正常判据）
        if (out_.ring_pulses >= cfg_.ring_pulses_max) {
            out_.ring_guard_hit = true;
            enter_window2(in, /*angle_trigger=*/false);
            return;
        }
        // 兜底 2：连续异常帧（yaw 明显坏了）→ 也交给编码器，别用坏数据判角度
        if (!accumulate_yaw_checked(in, out_.yaw1_deg) && yaw_glitch_run_ >= 3) {
            return;
        }

        // 工作边（单边选择）：环中间（累计角到 work_side_angle_deg，默认 80°）时
        // 按当时实际在用的边锁定——那个位置正常只剩一条边可用（单边），
        // 哪一侧在用就锁哪一侧；若当帧还是双边/都没有，就往后等到出现单边为止。
        if (out_.work_side_source == 0 &&
            std::fabs(out_.yaw1_deg) >= cfg_.work_side_angle_deg) {
            const int side = (in.left_edge_used && !in.right_edge_used) ? -1
                           : ((in.right_edge_used && !in.left_edge_used) ? 1 : 0);
            if (side != 0) {
                out_.work_side = side;
                out_.work_side_source = 1;
            }
        }

        // 到阈值还要"连续 N 帧"且"由足够多的合格增量帧堆出来"才算数
        if (std::fabs(out_.yaw1_deg) < cfg_.yaw1_deg ||
            out_.yaw_good_frames < std::max(1, cfg_.yaw_min_frames)) {
            yaw_over_run_ = 0;
            return;
        }
        if (++yaw_over_run_ < std::max(1, cfg_.yaw_confirm_frames)) return;
        enter_window2(in, /*angle_trigger=*/true);
    }

    void update_window2(const Input& in) {
        // 单边循迹窗口：进窗口 2 时先按 work_side 单边走 single_frames 帧，再回双边。
        // 倒计时在这里推进；上位机看 single_side / single_frames_left。
        if (out_.single_frames_left > 0) {
            --out_.single_frames_left;
            out_.single_side = (out_.single_frames_left > 0) ? out_.work_side : 0;
        } else {
            out_.single_side = 0;
        }
        out_.d2_pulses = distance_from_base(in);
        latch_corner(in.left_valid, in.left_turn_deg, cfg_.turn2_left,
                     cfg_.corner_hold_frames, left_run_, out_.left_latched);

        const bool in_window = out_.d2_pulses >= cfg_.d2_min_pulses &&
                               out_.d2_pulses <= cfg_.d2_max_pulses;
        if (in_window && out_.left_latched) {
            out_.state = State::kRound2;
            out_.single_side = 0;          // 进环岛 2 一定回双边
            out_.single_frames_left = 0;
            out_.work_side = 0;            // 环岛 2 重新按自己的 80° 实测锁工作边
            out_.work_side_source = 0;
            yaw_prev_ = in.yaw_deg;
            out_.yaw2_deg = 0.0;
            enter_stage(in);         // 圈内里程基线（环岛 2 重新起算）+ 合格帧计数清零
            return;
        }
        if (out_.d2_pulses > cfg_.d2_max_pulses) {
            out_.single_side = 0;
            out_.single_frames_left = 0;
            out_.reason = DoneReason::kWindowMissed;
            out_.state = State::kDone;
        }
    }

    void update_round2(const Input& in) {
        out_.ring_pulses = stage_distance(in);
        // 兜底 1：圈内编码器到顶 → 直接结束（最终保护，不启动单边窗口）
        if (out_.ring_pulses >= cfg_.ring_pulses_max) {
            out_.ring_guard_hit = true;
            out_.reason = DoneReason::kRoundabout;
            out_.state = State::kDone;
            out_.single_side = 0;
            out_.single_frames_left = 0;
            return;
        }
        // 兜底 2：连续异常帧 → 不再用 yaw 判，等编码器兜底
        if (!accumulate_yaw_checked(in, out_.yaw2_deg) && yaw_glitch_run_ >= 3) {
            return;
        }
        // 工作边（单边选择）：和环岛 1 同一判据——环中累计角到 80° 时按实际在用的边锁定。
        // （环岛 2 进入时已清零，所以这里锁的是环岛 2 自己的那条）
        if (out_.work_side_source == 0 &&
            std::fabs(out_.yaw2_deg) >= cfg_.work_side_angle_deg) {
            const int side = (in.left_edge_used && !in.right_edge_used) ? -1
                           : ((in.right_edge_used && !in.left_edge_used) ? 1 : 0);
            if (side != 0) {
                out_.work_side = side;
                out_.work_side_source = 1;
            }
        }
        if (std::fabs(out_.yaw2_deg) < cfg_.yaw2_deg ||
            out_.yaw_good_frames < std::max(1, cfg_.yaw_min_frames)) {
            yaw_over_run_ = 0;
            return;
        }
        if (++yaw_over_run_ < std::max(1, cfg_.yaw_confirm_frames)) return;
        // 角度条件到 → 圆环结束；和环岛 1 退出一样，开头 single_frames 帧单边循迹
        out_.reason = DoneReason::kRoundabout;
        out_.state = State::kDone;
        if (cfg_.single_frames > 0 && out_.work_side != 0) {
            out_.single_frames_left = cfg_.single_frames;
            out_.single_side = out_.work_side;   // 这一帧就开始单边
        } else {
            out_.single_frames_left = 0;
            out_.single_side = 0;
        }
    }

    // DONE 之后的单边窗口倒计时（环岛 2 退出触发；语义和窗口 2 里那段一致）
    void update_done_carry() {
        if (out_.single_frames_left > 0) {
            --out_.single_frames_left;
            out_.single_side = (out_.single_frames_left > 0) ? out_.work_side : 0;
        } else {
            out_.single_side = 0;
        }
    }

    Config cfg_;
    Output out_;

    std::int32_t start_l_ = 0;   // 起点基线（d2_from_start 用）
    std::int32_t start_r_ = 0;
    std::int32_t base_l_ = 0;    // 当前窗口基线
    std::int32_t base_r_ = 0;
    std::int32_t stage_l_ = 0;   // 进环岛 1/2 时的脉冲基线（圈内编码器兜底用）
    std::int32_t stage_r_ = 0;
    double yaw_prev_ = 0.0;
    int yaw_over_run_ = 0;   // 累计偏航连续超过门限的帧数（yaw_confirm_frames 用）
    int yaw_glitch_run_ = 0; // 连续异常增量帧数（yaw 坏了就别信它）
    int left_run_ = 0;
    int right_run_ = 0;
};

}  // namespace roundabout
