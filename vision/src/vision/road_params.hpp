// road_params.hpp — 掩码流水线 / 中线跟踪要的全部旋钮（显式传入，不读全局）
//
// 为什么要有这个结构：RoadTracker 里原来直接读 gcs::tuning.*，一共 19 处。
// 等于把「道路识别算法」和「HTTP 调参口」焊在一起：想单独跑一遍掩码流水线，
// 就得先把全局参数表、gcs_control.hpp、runtime_cpu.hpp 全拉进来。
// 现在改成「边界上快照一次 → 显式传进去」，算法侧零全局依赖。
//
// 快照的时机仍然是每帧一次（main 里 road_params_from_tuning()），所以 /set 改了
// 参数下一帧就生效，现场调参的行为和以前完全一样。
//
// 字段默认值必须与 gcs_control.hpp 里 kParams 的默认值一致；
// 万一不一致，只有「没人调用 set 时」才会露出来，属于最难查的那种 bug。
#pragma once

#include <array>

namespace trackmsg {

struct RoadParams {
    // ---- 掩码流水线（build_road_mask）----
    int band_count = 3;          // 画面纵向分几段（1..6）
    int otsu_min = 45;           // 自动 Otsu 下限
    int otsu_max = 180;          // 自动 Otsu 上限
    int near_gray_offset = 5;    // 近处灰度阈值 = 近处 P20 - 该值
    int sat_max = 60;            // 低饱和门限（路面判定的 S ≤ 该值）
    int v_min = 90;              // 亮度下限
    std::array<int, 6> band_thr{{-1, -1, -1, -1, -1, -1}};   // ≥0 = 手动阈值，覆盖自动 Otsu
    int close_w = 9;             // 闭运算核宽（补断口）
    int close_h = 5;
    int open_w = 3;              // 开运算核宽（去噪点）
    int open_h = 3;
    // ---- 显示用轮廓（extract_boundaries）----
    int contour_min_points = 5;
    int contour_min_area = 60;
    int contour_min_length = 40;
    // ---- 洞填充（fill_enclosed_road_holes）----
    int max_fillable_hole_area = 2500;    // 面积超过它「且」高超过下一项 = 障碍物，不填
    int max_fillable_hole_height = 45;
    // ---- 左右边沿（extract_component_edges）----
    int edge_jump_limit = 8;     // 相邻行边沿最大跳变 px，超过就钳住
    int edge_smooth_win = 7;     // 边沿滑动平均窗口（1 = 不平滑）
    // ---- 中线跟踪（track_center）----
    int curve_inner_gain = 0;    // 单侧布线时按边沿斜率放大半宽的百分比（0 = 只用半宽）
    int score_dist_weight = 4;   // 种子行打分里「目标点到路段距离」的乘数
    int missed_rows_limit = 6;   // 连续丢行上限，超过就停止向上跟踪
};

}   // namespace trackmsg