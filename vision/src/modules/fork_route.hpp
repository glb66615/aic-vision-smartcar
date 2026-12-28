#pragma once
// fork_route.hpp —— 岔道路径状态机（纯逻辑，无 OpenCV / ROS，可本机单测）
//
// 现场口径（2026-12-01 定稿，用户口述）：
//
//   ① 岔道地图：roundabout 判出 map == kFork
//   ② 里程门控：起点里程（start_odometer，和最终停车 70000、转弯分类 31000 同一把尺子）
//      ≥ unlock_pulses（默认 30000）
//   ③ ①②满足 → **解锁右窗口**（right_tip：画面上方那块黑区的向下尖点）
//   ④ 尖点把赛道分成左右两支：用**本帧中线取点**的 x 当分界
//         tip_x <  center_x → 尖点在我左边 → 右支是空的 → **走右岔道**
//         tip_x >= center_x → 尖点在我右边 → 走左侧 → **大弯道**（不注入，交回正常控制）
//   ⑤ 走右岔道后 → **解锁左窗口**（left_corner：左侧黑块的 L 折角）
//   ⑥ 左折角连续 left_confirm 帧有效 → **锁定**（此后不再更新位置）
//   ⑦ 锁定后它连续 miss_frames 帧消失 → **开始往右偏**（bias_px，ramp_frames 帧渐入）
//   ⑧ 从"开始偏的那一刻"的实时航向起算，|yaw − yaw0| ≥ exit_delta_deg（默认 50°）
//      → 退出，交回正常控制（偏移按 ramp_frames 帧渐出）
//
// 设计取舍：
//   · 只输出"该不该偏、偏多少"，不碰控制律本身；注入由调用方加到远端取点上。
//   · 阶段一旦锁定就锁死：地图状态机之后会变 kDone，但本机不再回退（避免抖动）。
//   · 大弯道分支直接 done，不注入 —— "选择左"不是要额外控制，而是不干预。
//   · 里程门控用 start_odometer 的累计脉冲，不是 roundabout 的 d1（岔道一判出 d1 就冻结）。

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace fork_route {

enum class Stage : std::uint8_t {
    kIdle = 0,        // 门控没过（没判出岔道 / 里程没到 / 关了）
    kWaitTip = 1,     // 已解锁右窗口，等尖点
    kRightBranch = 2, // 判为右岔道，等左折角
    kInject = 3,      // 左折角消失，正在往右偏
    kDone = 4,        // 结束（大弯道 / 转过 50° / 关了）
};

enum class Route : std::uint8_t {
    kNone = 0,
    kRightFork = 1,   // 走右岔道
    kBigCurve = 2,    // 走左 → 大弯道，不注入
};

inline const char* stage_name(Stage s)
{
    switch (s) {
        case Stage::kIdle: return "idle";
        case Stage::kWaitTip: return "wait_tip";
        case Stage::kRightBranch: return "right_branch";
        case Stage::kInject: return "inject";
        case Stage::kDone: return "done";
    }
    return "?";
}

inline const char* route_name(Route r)
{
    switch (r) {
        case Route::kNone: return "none";
        case Route::kRightFork: return "right_fork";
        case Route::kBigCurve: return "big_curve";
    }
    return "?";
}

struct Params {
    bool enable = true;
    double unlock_pulses = 30000.0;   // ② 里程门控
    double min_speed = 2.0;           // 速度太低不判（防止停车/推车时误锁）
    int tip_confirm = 2;              // ③ 尖点连续有效帧数才认
    int prefer = 0;                   // 0=按尖点位置自动判；1=强制右岔道；-1=强制大弯道
    int left_confirm = 2;             // ⑥ 左折角连续有效帧数才锁定
    int miss_frames = 3;              // ⑦ 锁定后连续消失帧数 → 开始偏
    double bias_px = 30.0;            // 往右注入的横向偏移（远端取点 x += bias）
    int ramp_frames = 10;             // 渐入/渐出帧数
    double exit_delta_deg = 50.0;     // ⑧ 相对开始偏的那一刻的航向变化
};

struct Input {
    bool fork_map = false;            // roundabout.map == kFork
    double mileage_pulses = 0.0;      // start_odometer
    double speed = 0.0;
    bool tip_valid = false;           // right_tip.valid
    double tip_x = 0.0;
    bool center_valid = false;        // 本帧中线取点（far 优先，退化用 near）
    double center_x = 0.0;
    bool left_corner_valid = false;   // left_corner.valid
    double yaw_deg = 0.0;             // 实时航向（下位机 0x10）
};

struct Output {
    Stage stage = Stage::kIdle;
    Route route = Route::kNone;
    bool tip_unlocked = false;
    bool left_unlocked = false;
    bool left_latched = false;
    int left_miss = 0;                // 锁定后连续消失帧数
    bool injecting = false;           // 是否处于"往右偏"阶段
    double bias_px = 0.0;             // 当前应叠加的横向偏移（已按 ramp 算好）
    double yaw0_deg = 0.0;            // 开始偏的那一刻的航向
    double yaw_delta_deg = 0.0;       // 相对 yaw0 的变化（绝对值）
};

namespace detail {
inline double wrap_deg(double d)
{
    while (d > 180.0) d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}
}  // namespace detail

class StateMachine {
public:
    void set_params(const Params& p) { p_ = p; }
    const Params& params() const { return p_; }
    const Output& snapshot() const { return out_; }

    void reset()
    {
        out_ = Output{};
        tip_run_ = 0;
        left_run_ = 0;
        ramp_ = 0.0;
        exiting_ = false;
    }

    // 返回是否处于注入状态（方便调用方直接拿去用）
    bool update(const Input& in)
    {
        // 关掉：立刻清空（偏移渐出交给调用方的 ramp 也行，这里直接 0）
        if (!p_.enable) {
            if (out_.stage != Stage::kDone) {
                out_ = Output{};
                out_.stage = Stage::kDone;
            }
            return false;
        }

        switch (out_.stage) {
            case Stage::kIdle: update_idle(in); break;
            case Stage::kWaitTip: update_wait_tip(in); break;
            case Stage::kRightBranch: update_right_branch(in); break;
            case Stage::kInject: update_inject(in); break;
            case Stage::kDone: break;   // 锁死，不回退
        }
        return out_.injecting;
    }

private:
    // ---- ① ② ③ 门控与解锁 ----
    void update_idle(const Input& in)
    {
        if (!in.fork_map) return;
        if (in.mileage_pulses < p_.unlock_pulses) return;
        if (std::fabs(in.speed) < p_.min_speed) return;
        out_.stage = Stage::kWaitTip;
        out_.tip_unlocked = true;
        tip_run_ = 0;
    }

    // ---- ④ 用尖点分左右 ----
    void update_wait_tip(const Input& in)
    {
        // 强制优先
        if (p_.prefer > 0) {
            enter_right_branch();
            return;
        }
        if (p_.prefer < 0) {
            out_.route = Route::kBigCurve;
            out_.stage = Stage::kDone;
            return;
        }
        if (!in.tip_valid || !in.center_valid) {
            tip_run_ = 0;
            return;
        }
        if (++tip_run_ < std::max(1, p_.tip_confirm)) return;

        if (in.tip_x < in.center_x) {
            enter_right_branch();          // 尖点在我左边 → 右支空着 → 走右岔道
        } else {
            out_.route = Route::kBigCurve;  // 尖点在我右边 → 走左 → 大弯道
            out_.stage = Stage::kDone;
        }
    }

    void enter_right_branch()
    {
        out_.route = Route::kRightFork;
        out_.stage = Stage::kRightBranch;
        out_.left_unlocked = true;
        left_run_ = 0;
        out_.left_latched = false;
        out_.left_miss = 0;
    }

    // ---- ⑤ ⑥ ⑦ 等左折角 → 锁定 → 等它消失 ----
    void update_right_branch(const Input& in)
    {
        if (!out_.left_latched) {
            if (in.left_corner_valid) {
                if (++left_run_ >= std::max(1, p_.left_confirm)) {
                    out_.left_latched = true;
                    out_.left_miss = 0;
                }
            } else {
                left_run_ = 0;
            }
            return;
        }
        // 已锁定：只数"连续消失"
        if (in.left_corner_valid) {
            out_.left_miss = 0;
            return;
        }
        if (++out_.left_miss >= std::max(1, p_.miss_frames)) {
            out_.stage = Stage::kInject;
            out_.injecting = true;
            out_.yaw0_deg = in.yaw_deg;     // ⑧ 从"开始控制"这一刻起算
            out_.yaw_delta_deg = 0.0;
            ramp_ = 0.0;
            exiting_ = false;
        }
    }

    // ---- ⑧ 往右偏，转到 exit_delta_deg 退出 ----
    void update_inject(const Input& in)
    {
        out_.yaw_delta_deg = std::fabs(detail::wrap_deg(in.yaw_deg - out_.yaw0_deg));

        const double step = 1.0 / static_cast<double>(std::max(1, p_.ramp_frames));
        if (!exiting_) {
            if (out_.yaw_delta_deg >= p_.exit_delta_deg) {
                exiting_ = true;               // 到 50°：开始渐出
            } else {
                ramp_ = std::min(1.0, ramp_ + step);
            }
        }
        if (exiting_) {
            ramp_ = std::max(0.0, ramp_ - step);
            if (ramp_ <= 0.0) {
                out_.stage = Stage::kDone;
                out_.injecting = false;
                out_.bias_px = 0.0;
                return;
            }
        }
        out_.bias_px = p_.bias_px * ramp_;
    }

    Params p_;
    Output out_;
    int tip_run_ = 0;
    int left_run_ = 0;
    double ramp_ = 0.0;
    bool exiting_ = false;
};

}  // namespace fork_route
