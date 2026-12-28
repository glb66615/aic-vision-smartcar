// track_edges.hpp — 一帧循迹结果的数据载体
//
// 原来定义在 capture_cv.cpp 里，overlay / snapshot / RoadTracker 三家都要用，
// 所以提出来单独放。这里只有数据，没有行为。
#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <vector>

namespace trackmsg {

// 拐点结果（modules/corner_detect.hpp 的 corner_detect::Corner 逐字段拷进来）。
// 显示路径（overlay）只读 valid/x/y/turn_deg，其余是 /state 诊断量。
struct Corner {
    bool valid = false;
    int x = 0;
    int y = 0;
    double tangent_deg = 0.0;   // 近端出射方向角
    double turn_deg = 0.0;      // 远端 − 近端切线角（左边界向右折为负）
    double rms_px = 0.0;        // 两侧窗拟合残差较大者
    // 诊断量：上报 /state，现场调参用
    double left_support_px = 0.0;   // 远端（较小 y）支撑弧长
    double right_support_px = 0.0;  // 近端（较大 y）支撑弧长
    int left_model = 0;             // 0=none 1=line 2=arc
    int right_model = 0;
    double coverage = 0.0;          // 两侧支撑内点比例的较小者
    int scale_votes = 0;            // 通过的尺度数
    // left_corner v2 诊断（2026-12-01 晚，只有左侧黑块折角会填）：
    //   失败原因码 / 命中窗口宽度 / 窄窗那一段的失败原因码。
    //   原因码见 modules/left_corner.hpp 的 Reject 枚举（0=ok）。
    int reject_code = 0;
    int win_cols = 0;
    int reject_narrow_code = 0;
};

struct CornerResult {
    Corner left;
    Corner right;
};

struct CornerRoi {
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
    bool empty() const { return w <= 0 || h <= 0; }
};

struct TrackEdges {
    // 本帧掩码诊断信息（原来走 find_track_edges_traced 的一堆出参）
    struct MaskInfo {
        int otsu = 0;          // 中间那一带的阈值（只给日志/上位机）
        int vmin_eff = 0;      // 近端自适应后的 V 下限
        int near_gray = -1;    // 近端灰度阈值（-1 = 没采到足够样本）
        int band_count = 0;
        std::array<int, 6> band_actual{{-1, -1, -1, -1, -1, -1}};
    };
    MaskInfo mask_info;
    cv::Mat mask;             // 本帧道路掩码（ROI 尺寸，行数 = frame.rows - image_roi_top）
    std::vector<cv::Point> left;
    std::vector<cv::Point> right;
    std::vector<cv::Point> center;   // y 递增（远 → 近），centerline.hpp 的二分依赖这个方向
    std::vector<std::vector<cv::Point>> road_boundaries;
    int lane_width_px = 0;    // 跨帧车道宽模型（单侧布线的半宽 = 该值/2）
    int lane_obs = -1;        // 本帧最后一次采到的车道宽观测（调试）
    int lane_upd = 0;         // 本帧更新车道宽模型的次数（调试）
    // 本帧中线实际用了哪条边（逐行统计后置位）：HUD 显示「左单边/右单边/双边」、
    // 环岛状态机判定工作边都用它。两边都在=双边；只剩一侧=单边。
    int used_left = 0;
    int used_right = 0;
    // 独立拐点静态观测（ROI 关闭时全零，不做拟合）：ROI 与结果都是 8080/8081 整图坐标。
    // 以前只在 publish_frame_snapshot 里临时算一次；最终停车要拿左拐点武装，
    // 所以提到主循环算一次，快照和停车共用。
    CornerRoi corner_roi;
    CornerResult corners;
    // 拐点的帧间确认结果（modules/corner_track.hpp）：单帧检测还不够，二值图边缘会抖，
    // 要连续几帧一致才 output valid。状态机本身放在 capture_cv 的主循环状态里（跨帧），
    // 这里只给快照/上位机看"这一帧的拐点处在哪个阶段"。
    int corner_status[2] = {0, 0};   // 0=lost 1=candidate 2=confirmed 3=holding
    Corner stop_corner;   // 预留：严格档左拐点（拐点算法删除后恒为默认值）
    int stop_corner_status = 0;
    // ---- 左侧黑块 Γ 折角（modules/left_corner.hpp，2026-12-01）----
    // 岔道口左侧黑块的"上边缘 + 右边缘"折角。纯观测：只进 8081 洋红点和 /state.left_corner，
    // 不进控制律、不进 roundabout 的拐点门限（那边要 45~60°，这个角实测 104° 会被过滤）。
    // 坐标是 8080/8081 整图坐标（已加 roi_top）；turn_deg 存的是折角（0~180°）。
    Corner left_block_corner;
    // ---- 右上黑块"向下楔形尖角"（modules/right_tip.hpp，2026-12-01）----
    // 与左折角互补：左边是 L（水平上边+近垂直右边），右上是 ∧（近垂直左臂+斜右臂）。
    // 同样纯观测：只进 8081 青色圈和 /state.right_tip。坐标是整图坐标；turn_deg 存转角（约 121°）。
    Corner right_tip_corner;
    // ---- 岔道路径状态机（modules/fork_route.hpp，2026-12-01）----
    // 岔道地图 + 里程 30000 解锁 → 尖点分左右 → 右岔道解锁左窗口 → 左折角锁定 →
    // 消失 3 帧开始往右偏 → 航向转 50° 退出。这里只放诊断量，控制用 bias_px。
    int route_stage = 0;          // 0=idle 1=wait_tip 2=right_branch 3=inject 4=done
    int route_kind = 0;           // 0=none 1=right_fork 2=big_curve
    int route_tip_unlocked = 0;
    int route_left_unlocked = 0;
    int route_left_latched = 0;
    int route_left_miss = 0;
    double route_bias_px = 0.0;   // 本帧实际叠加的横向偏移
    double route_yaw0 = 0.0;      // 开始偏那一刻的航向
    double route_yaw_delta = 0.0; // 相对 yaw0 的绝对变化
    // ---- 赛道到头最终停车（modules/end_stop.hpp）----
    // stop_state：0=UNARMED 1=ARMED(等上边缘到底) 2=STOPPED；stop_line_y = 上边缘画面行。
    int stop_state = 0;
    int stop_locked = 0;      // 已武装（判定窗口已锁）
    int stop_line_x0 = -1;    // 锁定窗口左边界（画面 x）
    int stop_line_x1 = -1;    // 锁定窗口右边界（画面 x）
    int stop_line_y = -1;     // 当前上边缘画面行（-1 = 还没测到）
    int stop_active = 0;      // 已触发最终停车
    int stop_confirm = 0;
    int stop_miss = 0;
    int stop_black = 0;
    int stop_cols = 0;        // band 内"路列"数（上边缘占比的分母）
    // 整幅掩码白像素占比（v2.6）：判据 b「画面全黑」的输入，也上报给 /state.stop.white
    // 现场定 all_black_ratio 就靠这个数（全黑画面里通常还剩一点噪点/反光）
    double stop_white = 1.0;
    int stop_seen_road = 0;   // 1 = 这次运行里见过有画面的帧（全黑停车的守卫）
    // ---- 最终停车的「起点里程」门控（2026-11-29 现场追加）----
    // 视觉到头条件满足后还要"从开始（发车后速度达标点）累计的左右轮平均脉冲 >=
    // stop_final_min_pulses"才允许真正停车；之前只报 blocked，不触发 0x03。
    int stop_blocked = 0;       // 1 = 视觉条件已满足但里程没到（HUD/上位机显示"等里程"）
    int stop_gate = 0;          // 1 = 里程门控已放行（或 stop_final_min_pulses=0 关闭）
    double stop_pulses = 0.0;   // 从起点基线累计的左右轮平均脉冲（/state.stop.enc）
    int stop_pulses_need = 0;   // 门控阈值（脉冲；0 = 关）
    int stop_started = 0;       // 1 = 起点基线已锁存（速度达标过）
    int stop_corner_x = 0;
    int stop_corner_y = 0;
    double stop_corner_turn = 0.0;
};

}   // namespace trackmsg