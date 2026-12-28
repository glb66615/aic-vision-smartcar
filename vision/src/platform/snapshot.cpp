// snapshot.cpp — 见 snapshot.hpp。字段搬运顺序与原来一致。
#include "platform/snapshot.hpp"

#include <memory>
#include <mutex>

namespace snapshot {

void publish(const Input& in)
{
    const trackmsg::TrackEdges& edges = *in.edges;
    const trackmsg::FrameTiming& timing = *in.timing;
    const trackmsg::SteerTerms& steer_terms = *in.steer;
    const trackmsg::DigitReport& digits = *in.digits;
    const trackmsg::RedReport& red = *in.red;
    const yellow_line::Result& measured_yellow = *in.measured_yellow;

    auto snap = std::make_shared<gcs::FrameSnapshot>();
    snap->frame = in.frame_count;
    snap->fps = in.fps;
    snap->near_valid = in.near.valid ? 1 : 0;
    snap->near_x = in.near.x;
    snap->near_y = in.near.y;
    snap->near_off = in.near.offset_px;
    snap->far_valid = in.far.valid ? 1 : 0;
    snap->far_x = in.far.x;
    snap->far_y = in.far.y;
    snap->far_off = in.far.offset_px;
    snap->yellow_valid = measured_yellow.valid ? 1 : 0;
    snap->yellow_area = measured_yellow.area;
    snap->yellow_box[0] = measured_yellow.box.x;
    snap->yellow_box[1] = measured_yellow.box.y;
    snap->yellow_box[2] = measured_yellow.box.width;
    snap->yellow_box[3] = measured_yellow.box.height;
    snap->yellow_conf = in.yellow_confidence;
    // 黄线状态机诊断量：面板参数（arm_frames/阈值/丢帧/冷却）的"现在走到哪了"
    snap->yellow_armed = in.yellow_armed ? 1 : 0;
    snap->yellow_lost = in.yellow_lost;
    snap->yellow_lost_target = in.yellow_lost_target;
    snap->yellow_events = in.yellow_events;
    snap->yellow_cooldown = in.yellow_cooldown;
    snap->yellow_reason = in.yellow_reason;
    snap->phase = in.stop_phase;
    snap->otsu = edges.mask_info.otsu;
    snap->vmin_eff = edges.mask_info.vmin_eff;
    snap->near_gray = edges.mask_info.near_gray;
    snap->roi_eff = in.roi_top_effective;
    snap->width = in.frame_cols;
    snap->height = in.frame_rows;
    snap->band_count_used = edges.mask_info.band_count;
    for (int band = 0; band < 6; ++band) snap->band_actual[band] = edges.mask_info.band_actual[band];
    snap->lane_w = edges.lane_width_px;
    snap->lane_obs = edges.lane_obs;
    snap->lane_upd = edges.lane_upd;
    // 赛道到头最终停车（end_stop.hpp）：/state.stop 那一块
    snap->stop_state = edges.stop_state;
    snap->stop_locked = edges.stop_locked;
    snap->stop_active = edges.stop_active;
    snap->stop_confirm = edges.stop_confirm;
    snap->stop_miss = edges.stop_miss;
    snap->stop_black = edges.stop_black;
    snap->stop_cols = edges.stop_cols;
    // v2.6：全黑判据的实测白占比 + "见过画面"守卫（现场定 stop_black_ratio 就靠这两个）
    snap->stop_white = edges.stop_white;
    snap->stop_seen_road = edges.stop_seen_road;
    // 2026-11-29：最终停车的起点里程门控（视觉到头条件满足后还要等累计脉冲到门槛才停）
    snap->stop_blocked = edges.stop_blocked;
    snap->stop_gate = edges.stop_gate;
    snap->stop_pulses = edges.stop_pulses;
    snap->stop_pulses_need = edges.stop_pulses_need;
    snap->stop_started = edges.stop_started;
    snap->stop_line_x0 = edges.stop_line_x0;
    snap->stop_line_x1 = edges.stop_line_x1;
    snap->stop_line_y = edges.stop_line_y;
    snap->stop_corner_x = edges.stop_corner_x;
    snap->stop_corner_y = edges.stop_corner_y;
    snap->stop_corner_turn = edges.stop_corner_turn;
    // 静态拐点观测：主循环 detect 之后就算好了（最终停车要拿左拐点武装），这里只搬运
    snap->corner_roi[0] = edges.corner_roi.x;
    snap->corner_roi[1] = edges.corner_roi.y;
    snap->corner_roi[2] = edges.corner_roi.w;
    snap->corner_roi[3] = edges.corner_roi.h;
    const trackmsg::Corner* corner_by_side[2] = {&edges.corners.left, &edges.corners.right};
    for (int side = 0; side < 2; ++side) {
        const trackmsg::Corner& corner = *corner_by_side[side];
        snap->corner_valid[side] = corner.valid ? 1 : 0;
        snap->corner_x[side] = corner.x;
        snap->corner_y[side] = corner.y;
        snap->corner_tangent[side] = corner.tangent_deg;
        snap->corner_turn[side] = corner.turn_deg;
        snap->corner_rms[side] = corner.rms_px;
        // 拐点判据的诊断量：现场就是靠这几个数判断"为什么这个拐点没被认"
        snap->corner_support_l[side] = corner.left_support_px;
        snap->corner_support_r[side] = corner.right_support_px;
        snap->corner_model_l[side] = corner.left_model;
        snap->corner_model_r[side] = corner.right_model;
        snap->corner_coverage[side] = corner.coverage;
        snap->corner_votes[side] = corner.scale_votes;
        snap->corner_status[side] = edges.corner_status[side];
    }
    // 左侧黑块 Γ 折角（modules/left_corner.hpp）：8080/8081 整图坐标 + 折角
    snap->lbc_valid = edges.left_block_corner.valid ? 1 : 0;
    snap->lbc_x = edges.left_block_corner.x;
    snap->lbc_y = edges.left_block_corner.y;
    snap->lbc_bend = edges.left_block_corner.turn_deg;
    // v2 诊断（2026-12-01 晚）：失败原因码 / 命中窗口 / 窄窗原因，现场不重编译也能看为什么测不到
    snap->lbc_rej = edges.left_block_corner.reject_code;
    snap->lbc_win = edges.left_block_corner.win_cols;
    snap->lbc_rejn = edges.left_block_corner.reject_narrow_code;
    // 右上黑块向下楔形尖角（modules/right_tip.hpp）
    snap->rtc_valid = edges.right_tip_corner.valid ? 1 : 0;
    snap->rtc_x = edges.right_tip_corner.x;
    snap->rtc_y = edges.right_tip_corner.y;
    snap->rtc_turn = edges.right_tip_corner.turn_deg;
    // 岔道路径状态机（modules/fork_route.hpp）
    snap->route_stage = edges.route_stage;
    snap->route_kind = edges.route_kind;
    snap->route_tip_unlocked = edges.route_tip_unlocked;
    snap->route_left_unlocked = edges.route_left_unlocked;
    snap->route_left_latched = edges.route_left_latched;
    snap->route_left_miss = edges.route_left_miss;
    snap->route_bias_px = edges.route_bias_px;
    snap->route_yaw0 = edges.route_yaw0;
    snap->route_yaw_delta = edges.route_yaw_delta;
    // 控制律分项：两个方位角、两项贡献、结果一起给出去，
    // 板端才看得出"打满是因为远端还是近端"
    snap->ctrl_far_deg = steer_terms.far_deg;
    snap->ctrl_near_deg = steer_terms.near_deg;
    snap->ctrl_far_term = steer_terms.far_term;
    snap->ctrl_near_term = steer_terms.near_term;
    snap->ctrl_cmd = steer_terms.command;
    snap->ctrl_sat = steer_terms.sat;
    // 数字识别 + 大小决策（上位机显示）
    snap->digits = digits.items;
    snap->tgt_digit = digits.target_digit;
    snap->tgt_x = digits.target_x;
    snap->tgt_y = digits.target_y;
    snap->tgt_state = digits.target_state;
    snap->tgt_clamped = digits.clamped;
    snap->tgt_shift = digits.shift;
    snap->tgt_alpha = digits.alpha;
    snap->tgt_obs_age_ms = digits.obs_age_ms;
    // 红区避让（modules/red_avoid.hpp，v4.0）：/state.red。state 0=IDLE 1=AVOID 2=RELEASE
    snap->red_valid = red.valid;
    snap->red_side = red.side;
    snap->red_state = red.state;
    snap->red_hold = red.hold;
    snap->red_corridor = red.corridor;   // v4.0：本帧生效走廊宽（px，0=不覆盖车道宽模型）
    snap->red_gap = red.gap;             // v4.0：触发时自由侧剩的缝宽（px）
    snap->red_clamped = red.clamped;
    snap->red_row = red.row;
    snap->red_row_raw = red.row_raw;   // v2.14：原图行号（触发判据用这个）
    for (int i = 0; i < 4; ++i) snap->red_box[i] = red.box[i];
    snap->red_count = red.count;   // 过闸门的红区个数 / 选中框面积
    snap->red_area = red.area;
    snap->red_enabled = red.enabled;   // 1=避让在工作，0=只报不控（red_avoid_enable=0）
    // 环岛 / 岔道地图状态机（modules/roundabout.hpp）：/state.roundabout
    if (in.roundabout_state != nullptr) {
        const roundabout::Output& ra = *in.roundabout_state;
        snap->round_state = static_cast<int>(ra.state);
        snap->round_map = static_cast<int>(ra.map);
        snap->round_reason = static_cast<int>(ra.reason);
        snap->round_d1 = ra.d1_pulses;
        snap->round_d2 = ra.d2_pulses;
        snap->round_yaw1 = ra.yaw1_deg;
        snap->round_yaw2 = ra.yaw2_deg;
        snap->round_ring_pulses = ra.ring_pulses;
        snap->round_yaw_frames = ra.yaw_good_frames;
        snap->round_guard = ra.ring_guard_hit ? 1 : 0;
        snap->round_work_side = ra.work_side;
        snap->round_work_src = ra.work_side_source;
        snap->round_single_side = ra.single_side;
        snap->round_single_left = ra.single_frames_left;
        snap->round_used_left = edges.used_left;
        snap->round_used_right = edges.used_right;
    }
    // 转弯类型识别（modules/turn_class.hpp）：/state.turn
    if (in.turn != nullptr) {
        const trackmsg::TurnClassState& tc = *in.turn;
        snap->turn_kind = static_cast<int>(tc.kind);
        snap->turn_unlocked = tc.unlocked ? 1 : 0;
        snap->turn_mileage = tc.mileage;
        snap->turn_in_turn = tc.in_turn ? 1 : 0;
        snap->turn_dpsi = tc.dpsi_deg;
        snap->turn_abs_dpsi = tc.abs_dpsi_deg;
        snap->turn_ds = tc.ds_pulses;
        snap->turn_r = tc.r_pulse;
        snap->turn_flips = tc.flips;
        snap->turn_l1 = tc.l1;
        snap->turn_yaw1 = tc.yaw1;
    }
    if (in.turn_last != nullptr) {
        const trackmsg::TurnClasser::Segment& seg = *in.turn_last;
        snap->turn_last_kind = static_cast<int>(seg.kind);
        snap->turn_last_dpsi = seg.dpsi_deg;
        snap->turn_last_r = seg.r_pulse;
    }
    // 盲右弯兜底（modules/blind_right_turn.hpp，2026-12-01）：/state.blind
    snap->blind_stage = in.blind_stage;
    snap->blind_overridden = in.blind_overridden;
    snap->blind_far_x = in.blind_far_x;
    snap->blind_far_y = in.blind_far_y;
    snap->blind_top_dist = in.blind_top_dist;
    snap->ms_mask = timing.mask;
    snap->ms_center = timing.center;
    snap->ms_ipm = timing.ipm;
    snap->ms_yel = timing.yel;
    snap->ms_draw = timing.draw;
    snap->ms_enc = timing.enc;
    snap->ms_corner = timing.corner;
    snap->ms_mask_colour = timing.mask_colour;
    snap->ms_mask_otsu = timing.mask_otsu;
    snap->ms_mask_cc = timing.mask_cc;
    snap->ms_mask_hole = timing.mask_hole;
    // 左右边界直接用"逐行扫描选中的 run 边界点"（edges.left/right），
    // 不再从轮廓按 x 均值硬分左右——轮廓可能一条线跨两侧，画出来会成为斜穿画面的假线
    snap->left.reserve(edges.left.size());
    for (const cv::Point& p : edges.left) snap->left.push_back({p.x, p.y});
    snap->right.reserve(edges.right.size());
    for (const cv::Point& p : edges.right) snap->right.push_back({p.x, p.y});
    snap->center.reserve(in.center_route->size());
    for (const cv::Point& p : *in.center_route) snap->center.push_back({p.x, p.y});
    std::lock_guard<std::mutex> lock(gcs::snapshot_mutex);
    gcs::snapshot = snap;
}

}   // namespace snapshot