// capture_cv: 摄像头采集 + 道路检测 + 黄线 HSV 检测 + MJPEG 推流 + 激光雷达转发
#include <opencv2/opencv.hpp>
#include "platform/mjpeg_streamer.hpp"
#include "vision/yellow_line_detect.hpp"
#include "vision/yellow_stop.hpp"
#include "vision/road_runs.hpp"
#include "vision/hsv_targets.hpp"     // 纯 OpenCV 目标定位（锥桶/红区/数字贴纸），替代 YOLO
#include "vision/sticker_digit.hpp"   // 数字贴纸：蓝圆矫正 64x64 + CNN 认 1~8 + 多帧投票
#include "platform/gcs_control.hpp"
#include "platform/lidar_x3.hpp"
#include "platform/runtime_cpu.hpp"
#include "platform/digit_worker.hpp"  // 数字识别 worker（单槽，跑在编码核）
#include "platform/tta_pool.hpp"      // TTA 变体池（分摊到 core0/core3）
#include "modules/steer_control.hpp"
#include "modules/digit_target.hpp"   // 数字大小决策：往数字更大的贴纸压过去（不越赛道边沿）
#include "modules/pick_ramp.hpp"      // 瞄准注入的斜坡（渐入/渐出，不再开关式跳变）
#include "modules/digit_scan.hpp"     // 数字识别：矫正 + CNN + 投票（worker 里同步跑）
#include "modules/centerline.hpp"    // 中线取点/滤波/平滑（纯逻辑，tests/test_centerline.cpp）
#include "vision/track_edges.hpp"    // 一帧循迹结果的数据载体
#include "vision/road_params.hpp"    // 掩码/中线要的旋钮（显式传入，不读全局）
#include "platform/frame_report.hpp" // 分段计时 / 取点 / 数字上报的值类型
#include "platform/overlay.hpp"      // 8081 叠加 + 每帧日志
#include "platform/snapshot.hpp"     // /state 快照
#include "modules/end_stop.hpp"
#include "modules/corner_detect.hpp"  // 拐点检测（纯头文件，v1 重写 2026-11-27）
#include "modules/left_corner.hpp"    // 左侧黑块 Γ 折角（岔道口左侧，2026-12-01）
#include "modules/right_tip.hpp"      // 右上黑块向下楔形尖角（2026-12-01）
#include "modules/fork_route.hpp"     // 岔道路径状态机（2026-12-01）
#include "modules/roundabout.hpp"     // 环岛/岔道地图状态机（纯头文件，2026-11-27）
#include "modules/turn_class.hpp"    // 转弯类型识别（直角/广域弯/大弯道，2026-11-30）
#include "modules/blind_right_turn.hpp" // 盲右弯兜底（T 字右拐视觉丢线，2026-12-01）
#include "modules/start_odometer.hpp" // 起点里程（最终停车的 70000 脉冲门控，tests/test_start_odometer.cpp）
#include "modules/red_avoid.hpp"      // 红区避让（自由侧单边 + 65px 走廊，tests/test_red_avoid.cpp）
#include "modules/red_edges.hpp"      // 红区上/下边缘选行与横向并集（tests/test_red_edges.cpp）
#include "modules/ring2_gate.hpp"     // 环岛2 丢牌后等待（锁存丢牌时刻，tests/test_ring2_gate.cpp）
#ifdef TRACK_ROBOT_WITH_ROS
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include "track_robot/serial_protocol.hpp"
#endif
#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <unistd.h>

using namespace cv;
using namespace std;

using trackmsg::TrackEdges;    // vision/track_edges.hpp
using trackmsg::FrameTiming;   // platform/frame_report.hpp
using trackmsg::PickPoint;
using trackmsg::DigitReport;

using SteadyClock = std::chrono::steady_clock;
inline double ms_since(const SteadyClock::time_point& started) {
    return std::chrono::duration<double, std::milli>(SteadyClock::now() - started).count();
}

constexpr int kFrameWidth = 320;
constexpr int kFrameHeight = 240;
// 中线行内平滑：相邻行最多差几 px + 局部拟合窗口 + 大跳变截断阈值
// 中值(3)+局部拟合负责去掉抖动，限幅只做防跳变的兜底。
constexpr int kCenterRowJumpLimit = 6;
constexpr int kCenterFitWindow = 21;   // 中线 Savitzky-Golay 局部拟合窗口
// 两侧都没有边沿时，沿上一行方向最多延续多少行（再远就不可信）
constexpr int kMaxCenterCarryRows = 120;
// 中线两侧离画面边框的余量：中心越过它就不再画（路已经出画，不再沿边框画竖线）
constexpr int kCenterSideMargin = 6;

void fill_enclosed_road_holes(Mat& road_mask, const trackmsg::RoadParams& params)
{
    // 直接对"黑块"做连通域，不再用 floodFill 找外部：
    // ROI 顶边是被人为裁黑的上方画面，跨过顶边的地面贴纸会被并进"外部"而永远填不掉，
    // 所以这里改判"黑块碰了哪条边"——只在碰左右边框时才当成画面外的地面保留。
    Mat black;
    bitwise_not(road_mask, black);
    const int kMaxFillableHoleArea = params.max_fillable_hole_area;
    const int kMaxFillableHoleHeight = params.max_fillable_hole_height;
    Mat labels, stats, centroids;
    const int count = connectedComponentsWithStats(
        black, labels, stats, centroids, 8, CV_32S);
    const int cols = road_mask.cols;
    // 先用 stats 判一遍哪些标号要填（只做 O(count) 的判断，不碰像素），
    // 再一趟扫描把要填的点刷白——比每个洞一次 setTo(labels==i) 少 count-1 次全图临时分配。
    vector<uchar> fill_label(static_cast<size_t>(count), 0);
    bool any_fill = false;
    for (int i = 1; i < count; ++i) {
        const int area = stats.at<int>(i, CC_STAT_AREA);
        const int height = stats.at<int>(i, CC_STAT_HEIGHT);
        // 只填"小碎洞/细长横条/地面贴纸"，保留又大又高的黑块（障碍物）。
        // - 小碎洞：反光、补丁（几十~几百 px）
        // - 细长横条：黄线胶带、标线、阴影（横跨整幅但只有十几行高）
        // - 地面贴纸：蓝底白字编号约 60x40 px（面积 ~1600、高 ~40），不能当障碍物
        // - 大障碍物：320x240 下 5000+ px、60+ 行高，必须保留，否则中线会直接穿过去
        if (area > kMaxFillableHoleArea && height > kMaxFillableHoleHeight) continue;
        const int left = stats.at<int>(i, CC_STAT_LEFT);
        const int width = stats.at<int>(i, CC_STAT_WIDTH);
        // 碰左/右边框的黑块是画面外的地面（路比画面宽），必须保留；
        // 顶边是人为裁黑的上方画面、底边是镜头下沿，小贴纸压在这两条边上也要填掉。
        if (left <= 0 || left + width >= cols) continue;
        fill_label[static_cast<size_t>(i)] = 1;
        any_fill = true;
    }
    if (!any_fill) return;   // 没有可填的洞：连整幅扫描都省掉
    for (int r = 0; r < labels.rows; ++r) {
        const int* label_row = labels.ptr<int>(r);
        uchar* mask_row = road_mask.ptr<uchar>(r);
        for (int c = 0; c < cols; ++c) {
            if (fill_label[static_cast<size_t>(label_row[c])]) mask_row[c] = 255;
        }
    }
}

// ===================================================
// 连通域边沿（智能车二值图常规链路）：
//   二值图(最大连通域+填洞) → 逐行取最左/最右白点(黑白边界)
//   → 只保留"真正的左右边线"（去掉画面边框、去掉朝上的远边界）
//   → 跳变剔除(相邻行限幅) → 中值+滑动平均
// 为什么加合法性判断：最大连通域的外轮廓包括
//   ① 白区顶到画面左右边框的那几行（那不是赛道边线，是画面截断）；
//   ② 白区朝上的"远边界"（障碍物边沿/赛道尽头）。
// 不加判断就会沿画面边框画竖线、沿远边界画一条斜线横穿画面。
// 边沿点列的平滑（中值+三角权滑平）与中线共用一份实现，见 modules/centerline.hpp。
using centerline::smooth_edge_series;

void extract_component_edges(
    const Mat& road_mask, int roi_top, int frame_cols,
    int jump_limit, int smooth_win,
    vector<Point>& left, vector<Point>& right)
{
    left.clear();
    right.clear();
    if (road_mask.empty()) return;
    jump_limit = std::max(2, jump_limit);
    smooth_win = std::max(1, smooth_win);
    const int rows = road_mask.rows;
    const int cols = road_mask.cols;

    // 逐行取最左/最右白点，只留"真边线"：不贴画面边框（那是画面截断），且向上延续
    // （上排也白），排除朝上的远边界/障碍物边沿
    struct RowPoint { int r; int x; };
    const auto is_white = [](uchar v) { return v != 0; };
    vector<RowPoint> cand[2];                 // [0]=左沿, [1]=右沿
    for (auto& c : cand) c.reserve(static_cast<size_t>(rows));
    for (int r = 1; r < rows; ++r) {          // r=0 没有上一行可比
        const uchar* row = road_mask.ptr<uchar>(r);
        const uchar* above = road_mask.ptr<uchar>(r - 1);
        const uchar* first = std::find_if(row, row + cols, is_white);
        if (first == row + cols) continue;    // 这一行没有路面
        const uchar* last = std::find_if(std::make_reverse_iterator(row + cols),
                                         std::make_reverse_iterator(row), is_white).base() - 1;
        const int left_x = static_cast<int>(first - row);
        const int right_x = static_cast<int>(last - row);
        if (left_x > 0 && left_x < cols - 1 && (above[left_x] != 0 || above[left_x + 1] != 0)) {
            cand[0].push_back({r, left_x});
        }
        if (right_x > 0 && right_x < cols - 1 &&
            (above[right_x] != 0 || above[right_x - 1] != 0)) {
            cand[1].push_back({r, right_x});
        }
    }

    // 只在"连续行"段内做跳变限幅+平滑：缺口 ≤3 行线性插值补全，>3 行截断另起一段
    // （远端可靠性低，强行外推会带偏；宁可少画一段）。限幅按远近分段：近端从严。
    const auto emit = [&](const vector<RowPoint>& points, vector<Point>& out) {
        const int near_row = rows * 7 / 10;
        const int mid_row = rows * 4 / 10;
        const int near_limit = std::max(2, jump_limit - 2);
        const int mid_limit = std::max(2, jump_limit);
        const int far_limit = std::max(2, jump_limit + 2);
        for (size_t i = 0; i < points.size();) {
            vector<RowPoint> run{points[i]};
            size_t j = i + 1;
            while (j < points.size()) {
                const int base_r = run.back().r;
                if (points[j].r - base_r - 1 > 3) break;
                for (int r = base_r + 1; r < points[j].r; ++r) {
                    run.push_back({r, run.back().x + (points[j].x - run.back().x) * (r - base_r) /
                                             (points[j].r - base_r)});
                }
                run.push_back(points[j++]);
            }
            if (run.size() >= 3) {            // 少于 3 行的碎片不画
                vector<int> xs;
                xs.reserve(run.size());
                for (const RowPoint& point : run) xs.push_back(point.x);
                // 从下往上（近处起点更可靠）钳跳变，限幅随行高分段
                for (int k = static_cast<int>(xs.size()) - 2; k >= 0; --k) {
                    const int limit = run[static_cast<size_t>(k)].r >= near_row ? near_limit
                                    : run[static_cast<size_t>(k)].r >= mid_row  ? mid_limit
                                                                                : far_limit;
                    xs[static_cast<size_t>(k)] = std::clamp(
                        xs[static_cast<size_t>(k)],
                        xs[static_cast<size_t>(k) + 1] - limit,
                        xs[static_cast<size_t>(k) + 1] + limit);
                }
                vector<int> smooth;
                smooth_edge_series(xs, smooth_win, smooth);
                out.reserve(out.size() + run.size());
                for (size_t k = 0; k < run.size(); ++k) {
                    out.emplace_back(std::clamp(smooth[k], 0, frame_cols - 1), run[k].r + roi_top);
                }
            }
            i = j;
        }
    };
    emit(cand[0], left);
    emit(cand[1], right);
}

// BGR -> 亮度 V + "低饱和"标志两路输出。
// 路面判定只要这两样（H 通道全程没人读），自己扫一遍比 cvtColor(BGR2HSV) 快一倍：
// 实测 320x240 从 1.53ms 降到 0.90ms，省下的就是一个每像素除法 + H 的分支。
// 判据用整数比较，不做除法：S ≤ sat_max  <=>  (max-min)*255 ≤ sat_max*max。
// 仅视觉主循环单线程调用，缓冲区由调用方复用。
static void bgr_to_val_low_sat(const Mat& bgr, Mat& val, Mat& low_sat, int saturation_max) {
    val.create(bgr.size(), CV_8UC1);
    low_sat.create(bgr.size(), CV_8UC1);
    for (int y = 0; y < bgr.rows; ++y) {
        const uchar* b = bgr.ptr<uchar>(y);
        uchar* v = val.ptr<uchar>(y);
        uchar* low = low_sat.ptr<uchar>(y);
        for (int x = 0; x < bgr.cols; ++x, b += 3) {
            const int mx = std::max(b[0], std::max(b[1], b[2]));
            const int mn = std::min(b[0], std::min(b[1], b[2]));
            v[x] = static_cast<uchar>(mx);
            low[x] = ((mx - mn) * 255 <= saturation_max * mx) ? 255 : 0;
        }
    }
}

// 全局参数表 -> RoadParams：只在边界上做这一次转换。
// 和下面的 end_stop_config_from_tuning() 是同一个套路：算法侧不再认识 gcs::tuning。
// 每帧调用一次（21 次 atomic load，~0.1µs），所以 /set 改参数下一帧就生效。
// 注意：RoadParams 的每个字段都必须在这里赋一次值——漏一个，那个参数就永远停在
// 结构体默认值上，`/set` 静默失效。改完跑 tools/check_road_params.py 自检。
static trackmsg::RoadParams road_params_from_tuning() {
    trackmsg::RoadParams params;
    params.band_count = gcs::tuning.band_count.load();
    params.otsu_min = gcs::tuning.otsu_min.load();
    params.otsu_max = gcs::tuning.otsu_max.load();
    params.near_gray_offset = gcs::tuning.near_gray_offset.load();
    params.sat_max = gcs::tuning.sat_max.load();
    params.v_min = gcs::tuning.v_min.load();
    for (int band = 0; band < 6; ++band) {
        params.band_thr[static_cast<size_t>(band)] = gcs::tuning.band_thr[band].load();
    }
    params.close_w = gcs::tuning.close_w.load();
    params.close_h = gcs::tuning.close_h.load();
    params.open_w = gcs::tuning.open_w.load();
    params.open_h = gcs::tuning.open_h.load();
    params.contour_min_points = gcs::tuning.contour_min_points.load();
    params.contour_min_area = gcs::tuning.contour_min_area.load();
    params.contour_min_length = gcs::tuning.contour_min_length.load();
    params.max_fillable_hole_area = gcs::tuning.max_fillable_hole_area.load();
    params.max_fillable_hole_height = gcs::tuning.max_fillable_hole_height.load();
    params.edge_jump_limit = gcs::tuning.edge_jump_limit.load();
    params.edge_smooth_win = gcs::tuning.edge_smooth_win.load();
    params.curve_inner_gain = gcs::tuning.curve_inner_gain.load();
    params.score_dist_weight = gcs::tuning.score_dist_weight.load();
    params.missed_rows_limit = gcs::tuning.missed_rows_limit.load();
    return params;
}

// 道路识别：掩码流水线 + 逐行中线跟踪。
// 状态（车道宽模型、复用缓冲区）收在成员里，替代原来的函数局部 static。
// 仅视觉主循环单线程调用。
class RoadTracker {
public:
    // 返回 false = 本帧中线不可用（edges 仍填了掩码/轮廓，供 8081 和 /state）
    // params 是这一帧的参数快照（road_params_from_tuning()），存在成员 p_ 里给
    // 下面所有私有函数用：算法侧不认识 gcs::tuning，只认这个结构。
    bool detect(const Mat& frame, const TrackEdges& previous_edges,
                TrackEdges& edges, int roi_top, const trackmsg::RoadParams& params)
    {
        p_ = params;
        edges = TrackEdges{};
        const auto mask_started = SteadyClock::now();
        build_road_mask(frame, roi_top, edges.mask_info, edges.mask);
        ms_mask_ = ms_since(mask_started);

        const auto center_started = SteadyClock::now();
        const bool tracked = track_center(frame, edges.mask, roi_top,
                                          previous_edges, edges);
        ms_center_ = ms_since(center_started);
        if (!tracked) {
            edges.lane_width_px = lane_width_px_;   // 失败也要带上，/state 才能看模型收敛
            edges.lane_obs = lane_obs_;
            edges.lane_upd = lane_upd_;
            return false;
        }
        edges.lane_width_px = lane_width_px_;
        edges.lane_obs = lane_obs_;
        edges.lane_upd = lane_upd_;
        // 左右边沿：最大连通域的黑白边界（逐行最左/最右白点 + 跳变剔除 + 平滑），只供 /state
        extract_component_edges(edges.mask, roi_top, frame.cols,
            p_.edge_jump_limit, p_.edge_smooth_win,
            edges.left, edges.right);
        return true;
    }

    // 8081 的黄线轮廓是"显示用"的：只有有人看预览（或要打日志计数）时才建。
    // 以前每帧都在 detect() 里跑一遍 findContours，纯属为没人看的画面烧 1~2ms。
    // params 传的是同一帧的快照：本函数可能单独调用（没人看 8081 时 detect 之后才跳过），
    // 不能假设 detect() 已经设过 p_。
    void build_display_boundaries(const Mat& road_mask, int roi_top,
                                  const trackmsg::RoadParams& params,
                                  vector<vector<Point>>& out)
    {
        p_ = params;
        extract_boundaries(road_mask, roi_top, out);
    }

    // 单边循迹：状态机指定接下来只用哪条边（-1 左单边 / +1 右单边 / 0 双边）。
    // 单边期间另一侧在 track_center 里按车道宽推出来参与算中线（不画线，只影响控制）。
    void set_single_edge(int side) { single_side_ = (side < 0) ? -1 : (side > 0 ? 1 : 0); }

    // 红区避让的单边"虚宽"覆盖（像素，半宽）：>0 时单边布线的中线 = 该侧边沿 ∓ 本值，
    // 不再用车道宽模型的一半。红区 65px 走廊 → 传 33（中线离自由侧边沿 33px）。
    // 0 = 不覆盖（环岛单边窗口仍然按车道宽模型推另一侧）。
    void set_single_half_override(int half_px)
    {
        single_half_override_ = (half_px > 0) ? half_px : 0;
    }

    // v2.11（2026-11-30）：环岛状态机说"现在在环里"（kRound1/kRound2）。
    // 环内只看得见内侧岛沿时半宽要收到 60（比出环窗口的 80 更贴），所以循迹器必须知道
    // 自己是在环内还是"环外但还在单边窗口里"——这两个的单边半宽不一样。
    void set_ring_inside(bool on) { ring_inside_ = on; }
    // 本帧单边实际吃到的半宽（px）；0/-1 = 走"车道宽/2"那档。只给日志/诊断用。
    int last_single_half() const { return last_half_px_; }

    double last_ms_mask() const { return ms_mask_; }
    double last_ms_center() const { return ms_center_; }
    void last_mask_breakdown(double& colour, double& otsu, double& cc, double& hole) const
    {
        colour = mask_ms_.colour;
        otsu = mask_ms_.otsu;
        cc = mask_ms_.cc;
        hole = mask_ms_.hole;
    }

private:
    // 本帧参数快照（detect() / build_display_boundaries() 入口赋值）
    trackmsg::RoadParams p_;
    // 车道宽度模型（跨帧保持）：只拿来算"单侧边沿 ± 半宽"。不能用本行可见宽度——
    // 路比画面宽时可见宽度就是整幅 320，半宽一加中线正好回到画面中心。
    // 下限放到 120：实车 IPM 图里单条车道只有 ~157px（实测 /state 的左右边沿差），
    // 原来下限 180 会卡住模型，单侧布线时半宽永远多给 ~12px，弯道里就压内线。
    // 初值定 160（=实车量到的单车道宽）：原来给 240，开机遇到"路比画面宽"
    // 的行（~300px）会一路带偏，半宽给到 140px，单侧布线直接压内线。
    int single_side_ = 0;  // 单边循迹：-1 左单边、+1 右单边、0 双边（状态机每帧给）
    // 红区避让用的临时半宽（像素，0 = 不覆盖）。和 single_side_ 一起形成"自由侧单边 + 走廊"：
    // 中线 = 该侧边沿 ∓ single_half_override_，红区那一侧的边不参与布线。
    int single_half_override_ = 0;
    // v2.11：是否在环岛内（kRound1/kRound2）。决定单边半宽吃 60（环内岛沿）还是 80（出环窗口）
    bool ring_inside_ = false;
    int last_half_px_ = -1;   // 本帧单边实际半宽（-1 = 没走固定档），只用于日志
    int lane_width_px_ = 160;
    int lane_obs_ = -1;    // 最近一次车道宽观测（/state 调试用）
    int lane_upd_ = 0;     // 本帧更新次数（/state 调试用）
    // 本帧分段耗时（ms），detect() 里填，/state 的 ms.mask / ms.center 取这两个
    double ms_mask_ = 0.0;
    double ms_center_ = 0.0;
    // 掩码流水线的分项耗时（colour/otsu/cc/hole），只用来定位瓶颈
    struct MaskMs {
        double colour = 0.0;
        double otsu = 0.0;
        double cc = 0.0;
        double hole = 0.0;
    } mask_ms_;
    Mat band_otsu_;   // 分带 Otsu 的临时出参缓冲（每帧复用，别在循环里 new）
    // 宽度模型改成"抗噪"版：单帧取干净行宽度的中位数丢进环形缓冲（约 3 秒），模型取缓冲的 30 分位。
    // 贴边只会把宽度量得更大（多出来的全是白），低分位才接近真实车道宽；
    // 原来的单帧 EMA 会被宽口的 284px 拖到 298，单侧布线半宽直接给到 149px。
    std::array<int, 96> lane_hist_{};
    int lane_hist_n_ = 0;   // 缓冲里已有的帧数
    int lane_hist_i_ = 0;   // 下一个写入位置
    std::vector<int> lane_frame_widths_;   // 本帧干净行宽度（复用，避免每帧分配）
    // 连续多少帧一次都没入样：用来触发"重新学宽度"的逃生阀
    int lane_no_sample_frames_ = 0;
    // 每帧复用同一批缓冲区：尺寸不变时 OpenCV 不会重新分配内存，
    // 省掉 30fps 主循环里反复 malloc/free 的开销
    Mat gray_, blurred_, gray_binary_;
    Mat val_, low_sat_;   // 路面判定要的亮度 / 低饱和标志（替代原来的 HSV 三通道图），尺寸 = ROI
    vector<vector<Point>> contour_scratch_;   // findContours 的出参缓冲（每帧复用）

    // 入样闸门：只有"跟现有模型差不多"的宽度才喂进模型。
    // 实测踩过的坑：宽口路段（路比画面宽）连续几百帧量到 ~300px，30 分位也压不下来，
    // 模型被拖到 281 → 单侧布线给 140px 半宽，弯道里直接压到内线。
    // 所以先用模型挡住离谱值；连续 kLaneWidthRelearnFrames 帧一无所获时再放宽，避免锁死。
    static constexpr int kLaneWidthRelearnFrames = 900;   // ≈30 秒 @30fps
    bool lane_width_plausible(int width) const {
        const bool relaxed = lane_no_sample_frames_ >= kLaneWidthRelearnFrames;
        const int lower = lane_width_px_ * (relaxed ? 50 : 65) / 100;
        const int upper = lane_width_px_ * (relaxed ? 160 : 135) / 100;
        return width >= lower && width <= upper;
    }

    // 本帧只喂一个数（干净行宽度的中位数），模型取环形缓冲的 30 分位
    void push_lane_width(int width) {
        if (width <= 0) return;
        lane_no_sample_frames_ = 0;
        lane_hist_[lane_hist_i_] = width;
        lane_hist_i_ = (lane_hist_i_ + 1) % static_cast<int>(lane_hist_.size());
        if (lane_hist_n_ < static_cast<int>(lane_hist_.size())) ++lane_hist_n_;
        std::array<int, 96> sorted = lane_hist_;
        std::sort(sorted.begin(), sorted.begin() + lane_hist_n_);
        lane_width_px_ = std::clamp(sorted[lane_hist_n_ * 3 / 10], 120, 320);
    }

    void build_road_mask(const Mat& frame, int roi_top,
                         TrackEdges::MaskInfo& info, Mat& road_mask)
    {
        // /set 已按参数表校验过范围（gcs_control.hpp kParams），这里只保留不兜底就会越界的几处
        info.band_count = p_.band_count;                 // 1..6
        const int otsu_min = std::clamp(p_.otsu_min, 0, 254);
        const int otsu_max = std::max(otsu_min + 1, p_.otsu_max);
        const int saturation_max = p_.sat_max;
        int brightness_min = p_.v_min;
        info.vmin_eff = brightness_min;
        int near_gray = -1;

        // 只在 ROI 上算灰度和"亮度/低饱和"：画面顶上 roi_top 行本来就被裁掉，
        // 全画幅扫一遍是白干（320x240 里 50 行 ≈ 21%，这里省的就是这部分）。
        const auto t_colour = SteadyClock::now();
        const Rect roi_rect(0, roi_top, frame.cols, frame.rows - roi_top);
        const Mat frame_roi = frame(roi_rect);
        cvtColor(frame_roi, gray_, COLOR_BGR2GRAY);
        bgr_to_val_low_sat(frame_roi, val_, low_sat_, saturation_max);
        const Mat gray_roi = gray_;
        const Mat val_roi = val_;
        const Mat low_sat_roi = low_sat_;
        mask_ms_.colour = ms_since(t_colour);

        const auto t_otsu = SteadyClock::now();
        gray_binary_.create(gray_roi.size(), CV_8UC1);
        gray_binary_.setTo(0);
        GaussianBlur(gray_roi, blurred_, Size(3, 3), 0);

        // 近端自适应：画面下 1/4、中间一半宽度取 V 的 P20，反推"路面亮度下限"；
        // 灰度 P20 再兜一层，防止反光/阴影把整幅亮度带偏
        array<int, 256> near_gray_histogram{};
        array<int, 256> near_value_histogram{};
        int near_sample_count = 0;
        const int minimum_sample_value = std::max(45, brightness_min - 35);
        for (int y = std::max(roi_top, frame.rows * 3 / 4) - roi_top; y < val_roi.rows; ++y) {
            const uchar* val_row = val_roi.ptr<uchar>(y);
            const uchar* low_sat_row = low_sat_roi.ptr<uchar>(y);
            const uchar* gray_row = blurred_.ptr<uchar>(y);
            for (int x = frame.cols / 4; x < frame.cols * 3 / 4; ++x) {
                if (!low_sat_row[x] || val_row[x] < minimum_sample_value) continue;
                ++near_gray_histogram[gray_row[x]];
                ++near_value_histogram[val_row[x]];
                ++near_sample_count;
            }
        }
        const auto percentile20 = [near_sample_count](const array<int, 256>& histogram) {
            int cumulative = 0;
            const int target = (near_sample_count * 20 + 99) / 100;
            for (int value = 0; value < 256; ++value) {
                cumulative += histogram[value];
                if (cumulative >= target) return value;
            }
            return 255;
        };
        if (near_sample_count >= 64) {
            brightness_min =
                std::max(0, std::min(brightness_min, percentile20(near_value_histogram) - 12));
            info.vmin_eff = brightness_min;
            near_gray = std::clamp(
                percentile20(near_gray_histogram) - p_.near_gray_offset,
                otsu_min, otsu_max);
            info.near_gray = near_gray;
        }

        // 分带 Otsu：带内先模糊再 Otsu，结果夹在 [otsu_min, otsu_max]；band_thr[i]≥0 时手动值优先；
        // 末带再与近端灰度阈值取 min
        array<int, 6> used_band_thresholds{};
        int used_bands = 0;
        for (int band = 0; band < info.band_count; ++band) {
            const int y0 = band * blurred_.rows / info.band_count;
            const int y1 = (band + 1) * blurred_.rows / info.band_count;
            if (y1 <= y0) continue;
            const Mat band_roi = blurred_(Rect(0, y0, blurred_.cols, y1 - y0));
            // 第一趟只是为了拿 Otsu 阈值，出参用成员缓冲（原来是每带 new 一个 Mat）
            int band_threshold = std::clamp(
                static_cast<int>(threshold(band_roi, band_otsu_, 0, 255, THRESH_BINARY | THRESH_OTSU)),
                otsu_min, otsu_max);
            const int manual_threshold = p_.band_thr[static_cast<size_t>(band)];
            if (manual_threshold >= 0) band_threshold = manual_threshold;
            if (band == info.band_count - 1 && near_gray >= 0) {
                band_threshold = std::min(band_threshold, near_gray);
            }
            info.band_actual[band] = band_threshold;
            used_band_thresholds[used_bands++] = band_threshold;
            // 第二趟直接二值化进 gray_binary_ 的对应带（省一次全带 Mat 分配 + copyTo）
            threshold(band_roi, gray_binary_(Rect(0, y0, blurred_.cols, y1 - y0)),
                      band_threshold, 255, THRESH_BINARY);
        }
        info.otsu = used_bands ? used_band_thresholds[used_bands / 2] : 0;
        mask_ms_.otsu = ms_since(t_otsu);

        const auto t_cc = SteadyClock::now();
        // 路面 = 低饱和 & V ≥ brightness_min（下限已在上面按近端 P20 自适应）& 分带灰度二值
        // 用 compare/bitwise_and（SIMD）替代逐像素分支，low_sat_ 本身就是 0/255，结果完全一致
        road_mask.create(val_roi.size(), CV_8UC1);
        compare(val_roi, Scalar(brightness_min), road_mask, CMP_GE);
        bitwise_and(road_mask, low_sat_roi, road_mask);
        bitwise_and(road_mask, gray_binary_, road_mask);
        // close 补断口（黄线横跨/反光），open 去小噪点
        morphologyEx(road_mask, road_mask, MORPH_CLOSE,
            getStructuringElement(MORPH_RECT, Size(p_.close_w, p_.close_h)));
        morphologyEx(road_mask, road_mask, MORPH_OPEN,
            getStructuringElement(MORPH_RECT, Size(p_.open_w, p_.open_h)));

        // 只保留"底部中央锚区里有足够像素"的最大连通域：把远处/侧面的白墙、别的车道剔掉
        Mat component_labels, component_stats, component_centroids;
        const int component_count = connectedComponentsWithStats(
            road_mask, component_labels, component_stats, component_centroids, 8, CV_32S);
        vector<int> anchor_pixels(static_cast<size_t>(component_count), 0);
        for (int y = road_mask.rows * 4 / 5; y < road_mask.rows; ++y) {
            const int* labels_row = component_labels.ptr<int>(y);
            for (int x = frame.cols / 4; x < frame.cols * 3 / 4; ++x) ++anchor_pixels[labels_row[x]];
        }
        int road_component = 0;
        int best_road_area = 0;
        for (int component = 1; component < component_count; ++component) {
            const int area = component_stats.at<int>(component, CC_STAT_AREA);
            if (anchor_pixels[component] >= 12 && area > best_road_area) {
                best_road_area = area;
                road_component = component;
            }
        }
        if (road_component == 0) {
            road_mask.setTo(0);
        } else {
            compare(component_labels, road_component, road_mask, CMP_EQ);
        }
        mask_ms_.cc = ms_since(t_cc);

        const auto t_hole = SteadyClock::now();
        fill_enclosed_road_holes(road_mask, p_);
        mask_ms_.hole = ms_since(t_hole);
    }

    // 白/黑交界轮廓：只用于 8081 画黄线，不参与中线。碰到画面/ROI 边框就断段，
    // 否则会沿边框画出一条假边线。
    // 注意：这是"显示用"的活（findContours + 每段点集 → 1~2ms），没人看 8081 时由调用方跳过。
    void extract_boundaries(const Mat& road_mask, int roi_top,
                            vector<vector<Point>>& boundaries)
    {
        boundaries.clear();
        // OpenCV 4 的 findContours 不改入参，不用再 clone 一份掩码
        findContours(road_mask, contour_scratch_, RETR_LIST, CHAIN_APPROX_SIMPLE);
        const int min_points = p_.contour_min_points;
        const double min_area = static_cast<double>(p_.contour_min_area);
        const double min_length = static_cast<double>(p_.contour_min_length);
        vector<Point> segment;
        const auto flush_segment = [&boundaries, &segment] {
            if (segment.size() >= 2) boundaries.push_back(std::move(segment));
            segment.clear();
        };
        for (const auto& contour : contour_scratch_) {
            if (static_cast<int>(contour.size()) < min_points || contourArea(contour) < min_area ||
                arcLength(contour, true) < min_length) continue;
            segment.clear();
            for (const Point& point : contour) {
                if (point.x == 0 || point.x == road_mask.cols - 1 ||
                    point.y == 0 || point.y == road_mask.rows - 1) {
                    flush_segment();
                    continue;
                }
                segment.emplace_back(point.x, point.y + roi_top);
            }
            flush_segment();
        }
    }

    bool track_center(const Mat& frame, const Mat& run_mask, int roi_top,
                      const TrackEdges& previous_edges, TrackEdges& edges)
    {
        // 上一帧中心线按行建查找表：原来每个候选 run 都要 O(n) 线性找最近点，
        // 现在降为 O(1) 的邻域查询
        lane_obs_ = -1;
        lane_upd_ = 0;
        lane_frame_widths_.clear();
        // 红区避让（v4.0）：自由侧单边 + 临时虚宽。两条边同时生效时才用覆盖半宽，
        // 否则上一次避让残留的 half 会影响正常双边循迹。
        const bool red_single = (single_side_ != 0 && single_half_override_ > 0);
        // ---- 单边半宽：三档（v2.11，2026-11-30 现场定）----
        //   ① 环岛内（状态机 kRound1/kRound2，只看得见内侧岛沿）  → single_half_inner_px = 60
        //      岛沿在弯内侧，车要贴得紧一点才不压岛。
        //   ② 出环窗口（single_side_ != 0，但已经不在环内，21 帧≈700ms） → single_half_fixed_px = 80
        //      那一段看得见的是外沿/路沿，留 80。
        //   ③ 其它（直道 / 宽口 / 一侧掉出画面）                    → 车道宽/2，**不做任何修正**
        // 红区避让（走廊口径）优先级最高，不受这三档影响。
        // 传法：center_from_sides 里 half = round(lane_width × 0.5 × scale) − reduce，
        // 所以给了固定半宽就把"车道宽"喂成 2×half、reduce 置 0（scale=1 时结果正好等于 half）。
        const int h_inner = std::max(12, gcs::tuning.single_half_inner_px.load());
        const int h_exit = std::max(12, gcs::tuning.single_half_fixed_px.load());
        int ring_half = -1;          // >0 = 环岛规则给的固定半宽；-1 = 走第③档
        if (!red_single) {
            if (ring_inside_) {
                ring_half = h_inner;             // ① 环内岛沿
            } else if (single_side_ != 0) {
                ring_half = h_exit;              // ② 出环窗口
            }
        }
        const int center_lane_width = red_single
            ? std::max(24, single_half_override_ * 2)
            : (ring_half > 0 ? ring_half * 2 : lane_width_px_);
        // 第③档不再做"减 10"之类的修正（现场口径：其它地方该多少就多少）。
        // 参数 single_half_reduce_px 保留但默认 0，等于不生效；红区走廊也一直是 0。
        const int single_half_reduce = 0;
        last_half_px_ = ring_half;   // 只用于日志/诊断：这一帧吃的是哪一档

        std::array<int, kFrameHeight> previous_center_lut;
        previous_center_lut.fill(-1);
        for (const Point& point : previous_edges.center) {
            if (point.y >= 0 && point.y < kFrameHeight && previous_center_lut[point.y] < 0) {
                previous_center_lut[point.y] = point.x;
            }
        }
        const auto previous_center_at = [&previous_center_lut](int y) {
            for (int offset = 0; offset <= 8; ++offset) {
                const int below = y + offset;
                if (below < kFrameHeight && previous_center_lut[below] >= 0) {
                    return previous_center_lut[below];
                }
                const int above = y - offset;
                if (above >= 0 && previous_center_lut[above] >= 0) {
                    return previous_center_lut[above];
                }
            }
            return -1;
        };

        // 中线逐行跟踪用的路段缓冲（并入 ≤gap 的缝、丢掉 <min 的段），直接读路面掩码
        vector<road_runs::Run> runs_scratch;
        const auto get_runs = [&](int y) -> const vector<road_runs::Run>& {
            road_runs::row_runs(run_mask, y - roi_top, std::max(12, frame.cols / 10), 0, runs_scratch);
            return runs_scratch;
        };
        const auto run_center = [](const road_runs::Run& run) { return (run.left + run.right) / 2; };

        const int seed_search_rows = std::min(24, frame.rows - roi_top);
        const auto score_run = [&](const road_runs::Run& run, int target_center) {
            const bool edgeless = run.left <= 1 && run.right >= frame.cols - 2;
            return std::abs(run_center(run) - target_center) * 3 - road_runs::run_width(run) +
                (edgeless ? frame.cols : 0);
        };
        // 第一遍按上一帧中心找种子；找不到再退化成"离画面中心最近"——
        // 刚换标定/场景突变时上一帧中心往往已经很极端，第一遍会一个都选不上。
        int seed_y = -1;
        road_runs::Run seed_run{};
        for (int pass = 0; pass < 2 && seed_y < 0; ++pass) {
            int best_score = std::numeric_limits<int>::max();
            const int distance_limit = pass == 0 ? frame.cols / 3 : frame.cols / 2;
            for (int y = frame.rows - 1; y >= frame.rows - seed_search_rows; --y) {
                const int prior = pass == 0 ? previous_center_at(y) : -1;
                const int target = prior >= 0 ? prior : frame.cols / 2;
                for (const road_runs::Run& run : get_runs(y)) {
                    if (std::abs(run_center(run) - target) > distance_limit) continue;
                    const int score = score_run(run, target);
                    if (score < best_score) {
                        best_score = score; seed_y = y; seed_run = run;
                    }
                }
            }
        }
        if (seed_y < 0) return false;

        // 种子段的中心也按"单侧边沿布线"算：两侧都没有边沿时退回上一帧中心，
        // 不能直接取中点（那就是画面中心 160）。红区避让期间用临时虚宽。
        int seed_center = run_center(seed_run);
        if (!road_runs::center_from_sides(
                seed_run.left > 1, seed_run.left, seed_run.right < frame.cols - 2, seed_run.right,
                center_lane_width, seed_center, 1.0, single_half_reduce)) {
            const int prior = previous_center_at(seed_y);
            seed_center = prior >= 0 ? prior : frame.cols / 2;
        }
        int previous_x = seed_center, older_x = seed_center;
        int previous_y = seed_y, older_y = seed_y;
        int missed_rows = 0, observed_rows = 1, carry_rows = 0, out_of_frame_rows = 0;
        int rows_used_left = 0, rows_used_right = 0;   // 本帧逐行统计：中线实际用了哪条边
        int first_y = seed_y;
        // 单侧布线要换算到"同一行"：车道的法向半宽投影到同一行上是 half*√(1+k²)，
        // k = |dx/dy| 是该侧边沿的斜率（θ=45° 时 1.41 倍）。放大多少由参数 curve_inner_gain(%)
        // 收敛：0 = 直接用半宽（压内线最紧），100 = 完全按几何放大，负数 = 比半宽更紧。
        int side_edge_x[2] = {-1, -1};  // [0]=左 [1]=右，上一次该侧真边沿的 x
        int side_edge_y[2] = {-1, -1};
        const auto edge_normal_scale = [&](int idx, int edge_x, int y) {
            if (side_edge_y[idx] < 0 || y >= side_edge_y[idx]) return 1.0;
            const double k = static_cast<double>(side_edge_x[idx] - edge_x) /
                static_cast<double>(side_edge_y[idx] - y);
            return road_runs::normal_scale_from_slope(k, p_.curve_inner_gain);
        };
        vector<Point> sampled_center{Point(previous_x, seed_y)};

        for (int y = seed_y - 1; y >= roi_top; --y) {
            const int row_gap = previous_y - y;
            const double slope = previous_y == older_y
                ? 0.0 : static_cast<double>(previous_x - older_x) / (previous_y - older_y);
            const int predicted_x = cvRound(previous_x + slope * row_gap);
            const int prior_center = previous_center_at(y);
            const int target_x = prior_center >= 0
                ? cvRound(predicted_x * 0.75 + prior_center * 0.25) : predicted_x;
            const vector<road_runs::Run>& runs = get_runs(y);
            const bool split_row = runs.size() >= 2;
            const road_runs::Run* best = nullptr;
            int best_score = std::numeric_limits<int>::max();
            for (const road_runs::Run& run : runs) {
                // 用"目标点到路段区间的距离"：多段并陈时目标 x 常落在两段之间，用中心距会两段都判太远
                const int interval_distance =
                    (target_x < run.left) ? (run.left - target_x)
                    : (target_x > run.right) ? (target_x - run.right) : 0;
                const int search_window = split_row
                    ? frame.cols / 3
                    : std::min(frame.cols / 3, 12 + row_gap * (7 + cvRound(std::abs(slope))));
                if (interval_distance > search_window) continue;
                // 宽段加分：越宽的路段越像"整条路"，-1 分/px 足够压过 4×距离项的抖动
                const int width_bonus = 2 * road_runs::run_width(run);
                // 上一帧中心落在这段里 = 最强先验：加分压过宽度项，否则"更宽但偏了"的段会被抢走
                const bool holds_prior = prior_center >= 0 && prior_center >= run.left &&
                    prior_center <= run.right;
                int score = interval_distance * p_.score_dist_weight -
                    width_bonus - (holds_prior ? 1000 : 0);
                // 红区单边模式：红区在路面掩码里是个洞，行内会被分成"红区两侧"两段。
                // 自由侧=右 → 段越靠右越好；自由侧=左 → 段越靠左越好。
                // 另外，整段落在目标"错误一侧"的段（右单边却完全在目标左侧）给重罚：
                // 用它的边算出来的中线会朝红区方向跑，只当没有别的候选时才用它。
                if (red_single) {
                    score += (single_side_ > 0) ? (frame.cols - 1 - run.right) : run.left;
                    const bool wrong_side = (single_side_ > 0) ? (run.right < target_x)
                                                               : (run.left > target_x);
                    if (wrong_side) score += 10000;
                }
                if (score < best_score) { best_score = score; best = &run; }
            }
            if (best == nullptr) {
                if (++missed_rows > p_.missed_rows_limit) break;
                continue;
            }
            // 单侧边沿布线：两边都在取中点；只有一侧就用这一侧 ± 半宽
            bool use_left = best->left > 1;                  // 贴左边框 = 左边沿缺失
            bool use_right = best->right < frame.cols - 2;   // 贴右边框 = 右边沿缺失
            // 单边循迹窗口（退环岛 1 后 700ms）：只用状态机锁定的那条边，
            // 另一侧强制当作"没有"，由 center_from_sides 按车道宽推出来。
            if (single_side_ != 0) {
                use_left = (single_side_ < 0);
                use_right = (single_side_ > 0);
            }
            // 两侧都在却宽得离谱：多半把另一条路并进来了，只信离目标近的一侧
            if (use_left && use_right &&
                road_runs::run_width(*best) > lane_width_px_ * 18 / 10) {
                (target_x <= run_center(*best) ? use_right : use_left) = false;
            }
            // 只有一侧真边沿时才要按法向投影（两侧取中点与边沿倾角无关）。
            // 红区避让的走廊口径是"同一行上的像素宽"（65px 走廊），不做法向投影：固定 1.0。
            const double normal_scale = (red_single || use_left == use_right)
                ? 1.0
                : edge_normal_scale(use_left ? 0 : 1, use_left ? best->left : best->right, y);
            int center = 0;
            if (road_runs::center_from_sides(
                           use_left, best->left, use_right, best->right, center_lane_width, center,
                           normal_scale, single_half_reduce)) {
                carry_rows = 0;
            } else {
                // 两侧都没有边沿（路比画面宽）：沿上一行中心竖直延续，绝不退回可见段中点；
                // 延续到路外（中心点已经是黑的）或延续太久就停。
                if (++carry_rows > kMaxCenterCarryRows) break;
                center = previous_x;
                if (center < kCenterSideMargin || center > frame.cols - 1 - kCenterSideMargin ||
                    run_mask.ptr<uchar>(y - roi_top)[std::clamp(center, 0, frame.cols - 1)] == 0) {
                    break;
                }
            }
            // 中心已经跑到画面外（路出画）：这一行不画，连续 2 行就结束，不沿边框画竖线。
            if (center < kCenterSideMargin || center > frame.cols - 1 - kCenterSideMargin) {
                if (++out_of_frame_rows >= 2) break;
                continue;
            }
            out_of_frame_rows = 0;
            center = std::clamp(center, kCenterSideMargin, frame.cols - 1 - kCenterSideMargin);
            if (use_left) { side_edge_x[0] = best->left; side_edge_y[0] = y; ++rows_used_left; }
            if (use_right) { side_edge_x[1] = best->right; side_edge_y[1] = y; ++rows_used_right; }
            older_x = previous_x; older_y = previous_y;
            previous_x = center; previous_y = y;
            // 只有"两侧都是真边沿"的宽度才干净：贴边段会把车道宽越修越大。
            if (use_left && use_right) {
                const int run_width = road_runs::run_width(*best);
                lane_obs_ = run_width;
                if (run_width >= 60 && run_width <= frame.cols * 2 / 3 &&
                    lane_width_plausible(run_width)) {
                    lane_frame_widths_.push_back(run_width);
                }
                ++lane_upd_;
            }
            missed_rows = 0; first_y = y; ++observed_rows;
            sampled_center.emplace_back(center, y);
        }

        // 每帧只喂一个数：本帧干净行宽度的中位数（个别宽行/窄行被中位数吃掉）
        if (!lane_frame_widths_.empty()) {
            std::vector<int>& widths = lane_frame_widths_;
            const std::size_t mid = widths.size() / 2;
            std::nth_element(widths.begin(), widths.begin() + mid, widths.end());
            push_lane_width(widths[mid]);
        } else {
            ++lane_no_sample_frames_;
        }

        if (observed_rows < 8 || seed_y - first_y < 12) return false;

        // 本帧中线实际用了哪条边：某一侧占到一半以上行数就算"在用"。
        // HUD 第三行（左单边/右单边/双边）和环岛状态机判工作边都看这两个标志。
        edges.used_left = (rows_used_left * 2 >= observed_rows) ? 1 : 0;
        edges.used_right = (rows_used_right * 2 >= observed_rows) ? 1 : 0;

        std::reverse(sampled_center.begin(), sampled_center.end());
        edges.center = std::move(sampled_center);
        // 种子行不一定落在最底行，底部会缺一截；沿掩码白点补到画面下边缘，
        // 外推段线性收到画面中线 x=cols/2，让蓝线在底边 (160,239) 与绿线重合。
        // 底边这几行都在控制点 y=210 以下，不影响 near/far 与转向。
        if (!edges.center.empty() && edges.center.back().y < frame.rows - 1) {
            const int base_x = std::clamp(edges.center.back().x, 0, frame.cols - 1);
            const int base_y = edges.center.back().y;
            const int last_y = frame.rows - 1;
            const int center_x = frame.cols / 2;
            const double span = static_cast<double>(last_y - base_y);
            while (edges.center.back().y < last_y) {
                const int next_y = edges.center.back().y + 1;
                const int row = next_y - roi_top;
                if (row < 0 || row >= run_mask.rows || run_mask.ptr<uchar>(row)[base_x] == 0) break;
                const double t = (next_y - base_y) / span;
                edges.center.emplace_back(cvRound(base_x + (center_x - base_x) * t), next_y);
            }
            if (edges.center.back().y == last_y) edges.center.back().x = center_x;
        }
        return true;
    }
};

bool parse_integer_argument(const char* text, int& value)
{
    const char* end = text + std::char_traits<char>::length(text);
    const auto result = std::from_chars(text, end, value);
    return result.ec == std::errc{} && result.ptr == end;
}

void print_usage(const char* program)
{
    cout << "Usage: " << program
         << " [--camera PATH] [--roi-top PIXELS] [--s-max VALUE] [--v-min VALUE]\n"
         << "         [--lidar-port DEVICE] [--lidar-baud VALUE] [--no-lidar]\n"
         << "  --camera      Camera device path; default is auto-detected from\n"
         << "                /dev/v4l/by-id (videoN numbering changes across reboots)\n"
         << "  --roi-top     ROI start in resized 320x240 image (0-239, default 50)\n"
         << "  --s-max       Maximum HSV saturation for road (0-255, default 60)\n"
         << "  --v-min       Minimum HSV brightness for road (0-255, default 90)\n"
         << "  --lidar-port  YDLIDAR serial device; default auto-detects /dev/ttyUSB*\n"
         << "  --lidar-baud  YDLIDAR baud rate (default 153600 per X3Pro manual)\n"
         << "  --no-lidar    Do not start the lidar reader thread\n"
         << "  --help        Show this help\n";
}

struct Options {
    int roi_top_pixels = 12;   // 原 50：画面顶部 0~50 行的远端信息会被整段裁掉，取小保留更多视野
    int saturation_max = 60;
    int brightness_min = 90;
    string camera_device;
    string lidar_port;
    int lidar_baud = 153600;   // YDLIDAR X3Pro 数据手册：153600 8N1
    bool lidar_enabled = true;
};

// 返回 true 表示应直接退出（help 或参数错误），退出码写 exit_code
bool parse_args(int argc, char** argv, Options& opt, int& exit_code)
{
    for (int i = 1; i < argc; ++i) {
        const string option = argv[i];
#ifdef TRACK_ROBOT_WITH_ROS
        if (option == "--ros-args") break;
#endif
        if (option == "--help") { print_usage(argv[0]); exit_code = 0; return true; }
        if (option == "--no-lidar") {
            opt.lidar_enabled = false;
            continue;
        }
        if (option == "--camera") {
            if (i + 1 >= argc) {
                cerr << "Missing value for " << option << endl;
                print_usage(argv[0]);
                exit_code = 2;
                return true;
            }
            opt.camera_device = argv[++i];
            continue;
        }
        if (option == "--lidar-port") {
            if (i + 1 >= argc) {
                cerr << "Missing value for " << option << endl;
                print_usage(argv[0]);
                exit_code = 2;
                return true;
            }
            opt.lidar_port = argv[++i];
            continue;
        }
        if (option != "--roi-top" && option != "--s-max" && option != "--v-min" &&
            option != "--lidar-baud") {
            cerr << "Unknown option: " << option << endl;
            print_usage(argv[0]);
            exit_code = 2;
            return true;
        }
        if (i + 1 >= argc) {
            cerr << "Missing value for " << option << endl;
            print_usage(argv[0]);
            exit_code = 2;
            return true;
        }
        int value = 0;
        if (!parse_integer_argument(argv[++i], value)) {
            cerr << "Invalid integer for " << option << endl;
            exit_code = 2;
            return true;
        }
        if (option == "--roi-top") opt.roi_top_pixels = value;
        else if (option == "--s-max") opt.saturation_max = value;
        else if (option == "--lidar-baud") opt.lidar_baud = value;
        else opt.brightness_min = value;
    }
    if (opt.roi_top_pixels < 0 || opt.roi_top_pixels >= kFrameHeight ||
        opt.saturation_max < 0 || opt.saturation_max > 255 ||
        opt.brightness_min < 0 || opt.brightness_min > 255) {
        cerr << "Parameter out of range" << endl;
        print_usage(argv[0]);
        exit_code = 2;
        return true;
    }
    return false;
}

// 重启后 /dev/videoN 的编号会变（例如 cedrus 抢占 video1，相机变成 video0），
// 所以优先按 /dev/v4l/by-id 里的稳定符号链接找摄像头。
string resolve_camera_device()
{
    namespace fs = std::filesystem;
    std::error_code ec;
    const string suffix = "-video-index0";
    for (const auto& entry : fs::directory_iterator("/dev/v4l/by-id", ec)) {
        const string name = entry.path().filename().string();
        if (name.size() > suffix.size() &&
            name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
            return entry.path().string();
        }
    }
    return {};
}

// 从 /params 现取一份到头停车配置（在线改参数下一帧就生效，不用重启）
static trackmsg::EndStopConfig end_stop_config_from_tuning()
{
    trackmsg::EndStopConfig config;
    config.row_ratio = gcs::tuning.stop_row_ratio.load();
    config.top_row = gcs::tuning.stop_top_row.load();
    config.confirm_frames = gcs::tuning.stop_confirm.load();
    config.regress_rows = gcs::tuning.stop_regress.load();
    config.col_white_ratio = gcs::tuning.stop_col_ratio.load();
    config.min_road_cols = gcs::tuning.stop_min_cols.load();
    config.gone_frames = gcs::tuning.stop_gone_frames.load();
    config.all_black_ratio = gcs::tuning.stop_black_ratio.load();
    config.frame_width = kFrameWidth;
    config.frame_height = kFrameHeight;
    return config;
}

// 从 /params 现取一份拐点检测配置（在线改参数下一帧就生效，不用重启）
static corner_detect::Config corner_config_from_tuning(bool strict)
{
    corner_detect::Config config;
    config.stride = gcs::tuning.corner_stride.load();
    config.win_near = gcs::tuning.corner_win_near.load();
    config.win_mid = gcs::tuning.corner_win_mid.load();
    config.win_far = gcs::tuning.corner_win_far.load();
    config.lag_short = gcs::tuning.corner_lag_short.load();
    config.lag_long = gcs::tuning.corner_lag_long.load();
    config.turn_min_deg = gcs::tuning.corner_turn_min.load();
    config.support_min_px = static_cast<double>(gcs::tuning.corner_support_min.load());
    config.bump_len_px = static_cast<double>(gcs::tuning.corner_bump_len.load());
    config.end_margin_rows = gcs::tuning.corner_end_margin.load();
    config.resid_rms_px = gcs::tuning.corner_resid_rms.load();
    config.min_scale_votes = gcs::tuning.corner_min_votes.load();
    if (strict) {
        // 严格档给"认错就停错"的用途（最终停车/岔道判定）：转角、支撑都取更严的一份，
        // 并要求三个尺度全部投票 —— 普通档两票就够，严格档少一票都不认。
        config.turn_min_deg =
            std::max(config.turn_min_deg, gcs::tuning.corner_turn_strict.load());
        config.support_min_px = std::max(
            config.support_min_px, static_cast<double>(gcs::tuning.corner_support_strict.load()));
        config.min_scale_votes = 3;
    }
    return config;
}

// 拐点帧间确认配置：普通档 confirm/hold 走参数（默认 2/2），严格档 3/0（丢一帧就不认）
static corner_detect::TrackConfig corner_track_config_from_tuning(bool strict)
{
    corner_detect::TrackConfig config;
    config.confirm_frames = gcs::tuning.corner_confirm.load();
    config.hold_frames = gcs::tuning.corner_hold.load();
    if (strict) {
        config.confirm_frames = 3;
        config.hold_frames = 0;
    }
    return config;
}

// 帧间状态是否"已确认"：holding 也算（丢失后短暂沿用上一帧，避免画面上闪没）
static bool corner_confirmed(corner_detect::Status status)
{
    return status == corner_detect::Status::kConfirmed || status == corner_detect::Status::kHolding;
}

// corner_detect::Corner → trackmsg::Corner（显示/上报用，逐字段拷）
static trackmsg::Corner to_trackmsg_corner(const corner_detect::Corner& src, bool confirmed)
{
    trackmsg::Corner dst;
    dst.valid = src.valid && confirmed;
    dst.x = src.x;
    dst.y = src.y;
    dst.tangent_deg = src.tangent_deg;
    dst.turn_deg = src.turn_deg;
    dst.rms_px = src.rms_px;
    dst.left_support_px = src.left_support_px;
    dst.right_support_px = src.right_support_px;
    dst.left_model = src.left_model;
    dst.right_model = src.right_model;
    dst.coverage = src.coverage;
    dst.scale_votes = src.scale_votes;
    return dst;
}

// 环岛/岔道状态机配置（modules/roundabout.hpp）：全部来自 /set 参数，改完下一帧生效
static roundabout::Config roundabout_config_from_tuning()
{
    roundabout::Config cfg;
    cfg.enable = gcs::tuning.roundabout_enable.load();
    cfg.start_speed = gcs::tuning.round_start_speed.load();
    cfg.start_frames = gcs::tuning.round_start_frames.load();
    cfg.d1_min_pulses = static_cast<double>(gcs::tuning.round_d1_min.load());
    cfg.d1_max_pulses = static_cast<double>(gcs::tuning.round_d1_max.load());
    cfg.d2_min_pulses = static_cast<double>(gcs::tuning.round_d2_min.load());
    cfg.d2_max_pulses = static_cast<double>(gcs::tuning.round_d2_max.load());
    cfg.turn1_left.sign = gcs::tuning.round_turn1_l_sign.load();
    cfg.turn1_left.min_deg = gcs::tuning.round_turn1_l_min.load();
    cfg.turn1_left.max_deg = gcs::tuning.round_turn1_l_max.load();
    cfg.turn1_right.sign = gcs::tuning.round_turn1_r_sign.load();
    cfg.turn1_right.min_deg = gcs::tuning.round_turn1_r_min.load();
    cfg.turn1_right.max_deg = gcs::tuning.round_turn1_r_max.load();
    cfg.turn2_left.sign = gcs::tuning.round_turn2_l_sign.load();
    cfg.turn2_left.min_deg = gcs::tuning.round_turn2_l_min.load();
    cfg.turn2_left.max_deg = gcs::tuning.round_turn2_l_max.load();
    cfg.d2_from_start = gcs::tuning.round_d2_from_start.load();
    cfg.yaw1_deg = gcs::tuning.round_yaw1.load();
    cfg.yaw2_deg = gcs::tuning.round_yaw2.load();
    cfg.corner_hold_frames = gcs::tuning.round_corner_hold.load();
    cfg.yaw_confirm_frames = gcs::tuning.round_yaw_confirm.load();
    cfg.yaw_jump_max_deg = gcs::tuning.round_yaw_jump_max.load();
    cfg.yaw_deadband_deg = gcs::tuning.round_yaw_deadband.load();
    cfg.yaw_min_frames = gcs::tuning.round_yaw_min_frames.load();
    cfg.ring_pulses_max = gcs::tuning.round_ring_pulses_max.load();
    cfg.yaw_source = gcs::tuning.round_yaw_source.load();
    cfg.single_frames = gcs::tuning.round_single_frames.load();
    cfg.work_side_angle_deg = gcs::tuning.round_work_angle.load();
    return cfg;
}

// ==================== 激光雷达 → 上位机（/scan.json） ====================
// 板子上不额外起进程：雷达解析线程在 capture_cv 内部，控制口按请求把最新一圈点云序列化。
namespace {
lidar::Driver* g_lidar_driver = nullptr;

// systemd stop / Ctrl+C：只置标志，由主循环正常退出后跑清理（关端口、停线程、关串口）。
// 原来 while(true) 后面那段清理基本执行不到，systemd 只能等 90s 超时再 SIGKILL。
volatile std::sig_atomic_t g_stop_requested = 0;
void on_stop_signal(int) { g_stop_requested = 1; }

std::string json_escape(const std::string& text)
{
    std::string out;
    out.reserve(text.size() + 8);
    for (const char ch : text) {
        switch (ch) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(ch) < 0x20) {
                    out += ' ';
                } else {
                    out += ch;
                }
        }
    }
    return out;
}

std::string scan_json_response()
{
    if (g_lidar_driver == nullptr) {
        return "{\"ok\":1,\"connected\":0,\"seq\":0,\"fps\":0,\"hz\":0,\"mode\":\"-\","
               "\"dev\":\"\",\"baud\":0,\"err\":\"lidar disabled\",\"pts\":[]}";
    }
    const lidar::Status status = g_lidar_driver->status();
    const std::shared_ptr<const lidar::Frame> frame = g_lidar_driver->latest();
    // 断开（拔雷达/串口出错）时不再吐上一圈的点，免得上位机留残影
    const bool emit_points = status.connected && frame != nullptr;

    std::ostringstream os;
    os << std::fixed;
    os << "{\"ok\":1"
       << ",\"connected\":" << (status.connected ? 1 : 0)
       << ",\"seq\":" << (emit_points ? frame->seq : 0)
       << ",\"fps\":" << std::setprecision(1) << status.fps
       << ",\"hz\":" << std::setprecision(1)
       << (status.hz > 0.0 ? status.hz : (frame ? frame->hz : 0.0))
       << ",\"mode\":\"" << status.mode << "\""
       << ",\"dev\":\"" << json_escape(status.device) << "\""
       << ",\"baud\":" << status.baud
       << ",\"err\":\"" << json_escape(status.err) << "\""
       << ",\"pts\":[";
    if (emit_points) {
        bool first = true;
        for (const lidar::Point& point : frame->points) {
            if (point.dist_mm <= 0) continue;
            if (!first) os << ",";
            first = false;
            os << "[" << std::setprecision(1) << point.angle_deg << ","
               << point.dist_mm << "]";
        }
    }
    os << "]}";
    return os.str();
}

#ifdef TRACK_ROBOT_WITH_ROS
// 控制口 /vehicle?cmd=... 的动作出口：capture_cv 注册，gcs_control.hpp 只拿函数指针
rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr g_action_publisher;

bool send_action_command(int command) {
    if (!g_action_publisher) return false;
    std_msgs::msg::UInt8 message;
    message.data = static_cast<std::uint8_t>(command);
    g_action_publisher->publish(message);
    return true;
}

// 控制口 /gain 直接改 gcs::tuning 里的前视项（见 gcs_control.hpp），
// 原来这里还有个 /control/tune 发布出口，但 serial_bridge 从来没有订阅者，已删。

long long steady_now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
#endif
}  // namespace

int main(int argc, char** argv) {
    Options opt;
    int exit_code = 0;
    if (parse_args(argc, argv, opt, exit_code)) return exit_code;

    // 命令行给的默认值灌入运行时参数（之后可由上位机 /set 在线修改）
    gcs::tuning.roi_top.store(opt.roi_top_pixels);
    gcs::tuning.sat_max.store(opt.saturation_max);
    gcs::tuning.v_min.store(opt.brightness_min);

    // 下位机停车回复（0x12）不再需要：黄线停车改成"连发 5 帧不等回执"，见 serial_bridge。

#ifdef TRACK_ROBOT_WITH_ROS
    rclcpp::init(0, nullptr);
    auto ros_node = std::make_shared<rclcpp::Node>("capture_cv");
    auto steer_publisher =
        ros_node->create_publisher<std_msgs::msg::Float32MultiArray>("/track/steer_cmd", 10);
    auto action_publisher =
        ros_node->create_publisher<std_msgs::msg::UInt8>("/control/action", 10);
    g_action_publisher = action_publisher;
    gcs::action_send_fn.store(&send_action_command);
    // 下位机遥测（serial_bridge_node 转发）：车况给 /state 和上位机
    auto vehicle_subscription = ros_node->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/vehicle/telemetry", 20,
        [](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            if (msg->data.size() < 8) return;
            std::lock_guard<std::mutex> lock(gcs::car_mutex);
            gcs::car.link = msg->data[0] > 0.5 ? 1 : 0;
            gcs::car.yaw = msg->data[1];
            gcs::car.gyro = msg->data[2];
            gcs::car.speed = msg->data[3];
            gcs::car.pulse_l = static_cast<int>(std::lround(msg->data[4]));
            gcs::car.pulse_r = static_cast<int>(std::lround(msg->data[5]));
            gcs::car.steer = msg->data[6];
            gcs::car.stops = static_cast<int>(std::lround(msg->data[7]));
            gcs::car.frame_age_ms = msg->data.size() >= 9
                ? static_cast<int>(std::lround(msg->data[8])) : -1;
            gcs::car.received_ms = steady_now_ms();
        });
    (void)vehicle_subscription;
#endif

    // 放在 rclcpp::init 之后：rclcpp 自己也装 SIGINT 处理器，这里覆盖成"置标志"，
    // 让主循环能先跑完清理（三个推流端口、控制口、雷达线程、相机）。
    std::signal(SIGINT, on_stop_signal);
    std::signal(SIGTERM, on_stop_signal);

    // 8081/8083 只给人看轮廓/原图，编码质量降到 75（省 core2 的 JPEG 时间，看不出差别）
    MJPEGStreamer streamer(8080);
    MJPEGStreamer binary_streamer(8081, 75);
    MJPEGStreamer raw_streamer(8083, 75);
    if (!streamer.start() || !binary_streamer.start() || !raw_streamer.start()) {
        cerr << "Error: failed to start MJPEG streamer" << endl;
        return -1;
    }
    gcs::ControlServer control_server(8082);
    if (!control_server.start()) {
        cerr << "Error: failed to start GCS control server" << endl;
        return -1;
    }
    gcs::ipm_set_size(kFrameWidth, kFrameHeight);   // 先告诉查表模块画布尺寸
    gcs::ipm_load_from_disk();   // 断电重启后自动恢复上次的逆透视标定

    // ---- 激光雷达：解析线程固定在 core 3，不额外起进程 ----
    lidar::Driver lidar_driver;
    if (opt.lidar_enabled) {
        g_lidar_driver = &lidar_driver;
        gcs::scan_json_fn.store(&scan_json_response);
        lidar_driver.start(opt.lidar_port, opt.lidar_baud, runtime::kLidar);
        cout << "[lidar] YDLIDAR X3Pro 线程已启动（core " << runtime::kLidar
             << "，设备 " << (opt.lidar_port.empty() ? "自动探测" : opt.lidar_port)
             << "，波特率 " << opt.lidar_baud << "）" << endl;
    } else {
        cout << "[lidar] 已禁用（--no-lidar）" << endl;
    }

    // ---- 主线程 = 采集+识别，固定到 core 1；OpenCV 不开多线程（避免跨核抢资源） ----
    runtime::pin_current_thread(runtime::kVision);
    cv::setNumThreads(1);
    cout << "[cpu] 主线程(采集+识别) core " << runtime::current_core()
         << " | 编码 core " << runtime::kEncode
         << " | 雷达+控制口 core " << runtime::kLidar
         << " | 系统+ROS core " << runtime::kOs << endl;

    cout << "GCS control API: :8082 (/ping /state /set /calib /preview.jpg /scan.json);"
         << " raw camera view: :8083" << endl;
    cout << "Camera view: port 8080; binary mask: port 8081"
         << " | ROI top: y=" << opt.roi_top_pixels << " px"
         << " | S max: " << opt.saturation_max
         << " | V min: " << opt.brightness_min << endl;
    // 黄线搜索窗口：跑在**原图**上，范围 = 相机裁剪线以下到画面底部（不依赖逆透视标定）
    cout << "Yellow-line detector: HSV on RAW frame, ROI y=raw_crop_top.." << (kFrameHeight - 1)
         << " (no road mask; independent of IPM calibration)"
         << " | low-pass alpha=" << gcs::tuning.yellow_conf_alpha.load()
         << " | 1st: seen>=" << gcs::tuning.yellow_high_early.load()
         << " stop after " << gcs::tuning.yellow_lost_early.load() << " lost"
         << " | 2nd+: seen>=" << gcs::tuning.yellow_high_late.load()
         << " stop after " << gcs::tuning.yellow_lost_late.load() << " lost"
         << " lost frames (a hit decays the counter by 1)"
         << " | stop-enable=" << gcs::tuning.yellow_stop_enable.load() << endl;

    if (opt.camera_device.empty()) {
        opt.camera_device = resolve_camera_device();
    }
    VideoCapture cap;
    if (!opt.camera_device.empty()) {
        cap.open(opt.camera_device, CAP_V4L2);
    } else {
        // 兜底：找不到 by-id 时退回固定索引（videoN 重启可能变，仅兜底，日志如实标注）
        cap.open(1, CAP_V4L2);
        if (cap.isOpened()) opt.camera_device = "fallback video index 1";
    }
    if (!cap.isOpened()) {
        cerr << "Error: Could not open camera " << opt.camera_device << "!" << endl;
        return -1;
    }
    cout << "Camera opened: " << opt.camera_device << endl;
    cap.set(CAP_PROP_FRAME_WIDTH, kFrameWidth);
    cap.set(CAP_PROP_FRAME_HEIGHT, kFrameHeight);

    // ---- 目标定位：纯 OpenCV（HSV + 形态学 + 椭圆拟合），不再用 YOLO ----
    // 为什么换掉 YOLO：Zero 2W 上 ncnn 跑 320 输入要 200ms、吃满 2 个核（整机 ~380%），
    // 结果 USB 摄像头被饿到静默停流（select() timeout，实测 30s~2min 必挂一次）。
    // 这三个目标都是颜色+形状特征极强的东西，HSV 阈值单帧只要 3~5ms。
    // 判据与阈值说明见 vision/hsv_targets.hpp；数字分类的输入口径见 vision/sticker_digit.hpp。
    target::Detector hsv_detector;
    target::Detector::Result det_result;   // 本帧检测结果（同步算，不需要线程/锁）
    trackmsg::DigitScanner digit_scanner;  // 数字识别（蓝圆矫正 + CNN + 投票），在 worker 里跑
    bool digit_ok = false;                 // CNN 是否加载成功
    {
        const char* home = std::getenv("HOME");
        const std::string prefix = home ? std::string(home) : std::string(".");
        // 路径可用环境变量覆盖：DIGIT_PARAM / DIGIT_BIN
        const char* env_dparam = std::getenv("DIGIT_PARAM");
        const char* env_dbin = std::getenv("DIGIT_BIN");
        const std::string dparam =
            env_dparam ? env_dparam : prefix + "/models/digit_cls/digit_cls.ncnn.param";
        const std::string dbin =
            env_dbin ? env_dbin : prefix + "/models/digit_cls/digit_cls.ncnn.bin";
        cout << "TARGET: HSV 定位已启用（无 YOLO）贴纸 H[" << hsv_detector.p.h_lo << ","
             << hsv_detector.p.h_hi << "] S>=" << hsv_detector.p.s_min << " 面积 "
             << hsv_detector.p.area_min << "~" << hsv_detector.p.area_max << " | 锥桶 H["
             << hsv_detector.p.cone_h_lo << "," << hsv_detector.p.cone_h_hi << "]"
             << " | 红区 H~0" << endl;
        // 数字分类 CNN（可选；加载失败只影响"认数字"，不影响找贴纸/锥桶/红区）
        digit_ok = digit_scanner.load(dparam, dbin, 1);
        // 调试落盘默认关：原来无条件写 20 张 PNG 到 SD 卡，会顶到主循环的帧预算。
        // 现场要看"CNN 到底看到了什么"时设 DIGIT_DUMP=1。
        if (std::getenv("DIGIT_DUMP") != nullptr) digit_scanner.set_dump(20);
        cout << "DIGIT: " << (digit_ok ? "CNN 已加载 " : "CNN 未加载 ") << dparam << endl;
        // 2026-12-02：TTA 池只在整个进程里起一次；开关由 digit_tta_enable 控制（当前默认开启）。
        // 即使不开 TTA，这两个线程也只是空等条件变量，不占 CPU。
        if (digit_ok) {
            const bool tta_ok = tta::Pool::instance().start(dparam, dbin);
            cout << "DIGIT: TTA 池 " << (tta_ok ? "就绪" : "不可用（退回单帧推理）")
                 << " | 开关 digit_tta_enable=" << gcs::tuning.digit_tta_enable.load() << endl;
        }
    }

    Mat frame;
    RoadTracker tracker;
    // 相机看门狗：最近一次成功拿到帧的时刻 + 重开次数（见循环里 frame.empty() 分支）
    auto last_good_frame = std::chrono::steady_clock::now();
    int reopen_count = 0;
    TrackEdges previous_edges;
    // 拐点帧间确认（modules/corner_detect.hpp 的 Tracker）：单帧检测会抖，
    // 普通档左右各一个、严格档左拐点一个，都是跨帧状态，必须放在主循环外。
    corner_detect::Tracker corner_track_left;
    corner_detect::Tracker corner_track_right;
    corner_detect::Tracker stop_corner_track;
    // 左侧黑块 Γ 折角（modules/left_corner.hpp）：跨帧确认状态在这里
    left_corner::Detector left_block_det;
    // 右上黑块向下楔形尖角（modules/right_tip.hpp）：跨帧确认状态在这里
    right_tip::Detector right_tip_det;
    // 岔道路径状态机（modules/fork_route.hpp）：跨帧阶段状态
    fork_route::StateMachine fork_route_sm;
    // 环岛/岔道地图状态机（modules/roundabout.hpp）：跨帧状态，必须放在主循环外
    roundabout::StateMachine roundabout_sm;
    // 转弯类型识别（modules/turn_class.hpp）：岔道地图 + 里程双门控，只判直角 / 大弯道
    trackmsg::TurnClasser turn_classer;
    bool turn_prev_unlocked = false;   // 上一帧解锁状态（变化才打日志）
    int turn_prev_kind = 0;            // 上一帧报告的类别（变化才打日志）
    // 盲右弯兜底（modules/blind_right_turn.hpp）：T 字右拐视觉丢线时替换 far 点
    blindright::Controller blind_right;
    vector<Point> previous_filtered_center;
    int frameCount = 0;
    // 相机连续空帧计数：掉线不立刻退出（见循环里的注释）
    int camera_failures = 0;
    YellowStopDetector stop_detector;
    trackmsg::EndStopDetector end_stop;   // 赛道到头最终停车（0x03，锁死直到重启）
    // 起点里程（最终停车门控）：与环岛状态机同一"开始"口径 —— 速度达标点锁存左右轮脉冲基线，
    // 累计到 stop_final_min_pulses 才允许最终停车。发车（0x07）重新起算；下位机重新上电自动重来。
    trackmsg::StartOdometer start_odometer;
    unsigned start_cmd_seen = gcs::start_command_seq.load(std::memory_order_relaxed);
    trackmsg::SteerTerms steer_terms;     // 本帧控制分项（/state + 日志 + 8081 用）
    // 数字大小决策：记住"要压哪张贴纸"，跨帧保持（选目标/滞回/hold 都在里面）
    trackmsg::DigitTarget digit_target;
    // 瞄准注入的斜坡：目标在时取点渐入瞄准点，目标没了渐出回中线（见 modules/pick_ramp.hpp）
    trackmsg::PickRamp pick_ramp;
    // v2.6（2026-11-29，环岛专项）：岔道行"冻结注入"用的记忆。
    // 现场症状：环岛入口压过牌之后又拐一下，后轮压内线。成因是岔道行本帧不注入
    // → 斜坡渐出归零 → 进环后重新注入时一步到位（等于一次阶跃）。
    // 现在：环岛 1/2 内遇到岔道行，直接沿用上一帧真正注入过的取点目标（不让渐出计时器走），
    // 等于把偏移**冻住**；进环后重新注入也按渐入走（pick_ramp.set_ease_resume）。
    // 直道/普通岔道完全不走这条路（has_last_injected 只在环岛内被读）。
    trackmsg::PickRampInput last_injected_pick;
    bool has_last_injected = false;
    int last_injected_digit = 0;      // 冻结有效期：目标换牌了就作废
    bool last_injected_unreadable = false;
    bool digit_freeze_now = false;    // 本帧是否在"冻结"（HUD/日志用）
    // v2.9：环岛 1/2 里"已经定案、但还没走到控制行(200)"—— 这一帧故意不注入
    bool digit_ring_wait_now = false;
    // v2.12：环岛 2 走"消失后才压"，这一帧是否在等牌消失
    bool digit_ring2_wait_now = false;
    // v2.13：环岛 2 从"最后一次看到牌"到现在过了多少 ms（等够了才动手，HUD/日志用）
    int digit_ring2_age_now = 0;
    // v2.15：环岛 2 的等待门控（modules/ring2_gate.hpp）—— 锁存第一次丢牌的时刻，
    // 等待期里牌闪回来一帧**不重启**计时（旧写法用 now-last_seen，闪一帧就归零）
    trackmsg::Ring2Gate ring2_gate;
    // v2.11：本帧是否处于环岛内（kRound1/kRound2），决定单边半宽吃 60 还是 80
    bool ring_inside_now = false;
    // 红区避让（modules/red_avoid.hpp，v4.0）：IDLE → AVOID（自由侧单边 + 走廊，固定 24 帧≈800ms）
    // → RELEASE（虚宽渐回车道宽）→ IDLE。状态机只出 side/corridor，布线在 RoadTracker 里做。
    trackmsg::RedAvoider red_avoider;
    // 状态跳变时打一行日志（IDLE/AVOID/RELEASE），其余帧不刷屏
    int red_state_prev = 0;
    // 最新一份识别结果，带**采集时刻**。跨帧保留：worker 算完才换，
    // 中间帧沿用旧结果——但决策层按 stamp_ms 判年龄，过期的不会被采信。
    trackmsg::DigitScanResult digit_scan;
    trackmsg::DigitWorker digit_worker;
    // 本帧喂给 DigitTarget 的观测（位置本帧、标签旧帧），缓冲区复用不每帧分配
    std::vector<trackmsg::DigitObs> digit_obs;
    if (digit_ok) {
        digit_worker.start(&digit_scanner, runtime::kEncode);
        cout << "[digit] 识别 worker 已启动（core " << runtime::kEncode
             << "，每 3 帧投一次，忙则丢帧）" << endl;
    }

    // 二值预览尺寸恒定 320x240：缓冲区提循环外复用，避免每帧重新分配
    Mat binary_preview(Size(kFrameWidth, kFrameHeight), CV_8UC1, Scalar(0));
    Mat binary_overlay;

    // 帧率统计（给上位机 /state 显示）
    double last_fps = 0.0;
    int fps_frames = 0;
    auto fps_started = std::chrono::steady_clock::now();

    while (!g_stop_requested) {
#ifdef TRACK_ROBOT_WITH_ROS
        if (!rclcpp::ok()) break;
        // 驱动一次 ROS 回调（遥测、参数命令等）。黄线停车不再等 0x12，这里只是例行 spin。
        rclcpp::spin_some(ros_node);
#endif
        cap >> frame;
        if (frame.empty()) {
            // 相机掉线不能直接 break：原来这里退出码是 0，systemd 的 Restart=on-failure
            // 不会重启，赛道上掉一次相机就永久停摆。
            //
            // 但**光靠"连续空帧计数"是救不回来的**：OpenCV 的 V4L2 read 在没数据时
            // 是阻塞 10 秒才返回空帧（cap_v4l 里 select 超时 10s），150 次 = 25 分钟，
            // 实际表现就是画面永久冻在某一帧。实测昨天 YOLO 吃满 CPU 时 30 秒~2 分钟必挂。
            // 所以这里改成"按墙钟判超时"：3 秒没新帧就 release + open 重开设备。
            const auto now_empty = SteadyClock::now();
            const double gap_s = std::chrono::duration<double>(now_empty - last_good_frame).count();
            if (gap_s > 3.0 && reopen_count < 100) {
                cerr << "WARN: camera no frame for " << static_cast<int>(gap_s)
                     << "s, reopening " << opt.camera_device << endl;
                cap.release();
                cap.open(opt.camera_device, CAP_V4L2);
                cap.set(CAP_PROP_FRAME_WIDTH, kFrameWidth);
                cap.set(CAP_PROP_FRAME_HEIGHT, kFrameHeight);
                last_good_frame = SteadyClock::now();
                ++reopen_count;
                continue;
            }
            if (gap_s > 60.0) {
                cerr << "Error: camera returned no frame for " << static_cast<int>(gap_s)
                     << "s, giving up" << endl;
                exit_code = 2;
                break;
            }
            usleep(20000);
            continue;
        }
        last_good_frame = SteadyClock::now();
        // 本帧采集时刻：识别 worker 拿它当观测时间戳，决策层据此判观测年龄。
        const std::int64_t frame_stamp_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                last_good_frame.time_since_epoch()).count();
        camera_failures = 0;
        if (frame.cols != kFrameWidth || frame.rows != kFrameHeight) {
            resize(frame, frame, Size(kFrameWidth, kFrameHeight));
        }

        // 目标定位跑在【逆透视前】的 320x240 工作画幅上：
        //   - 形状不受 IPM 标定影响（换标定不会让锥桶/贴纸"变形"）
        //   - 贴纸框随后会用同一张 ipm_h 投到俯视图去矫正认数字（那边又圆又大）
        // 单帧 3~5ms，所以直接同步算，不再有"检测线程 + 1s 看门狗"那套东西。
        // 相机裁剪线：raw_crop_top 以上是背景，检测只管线以下（= "逆透视前的裁剪图"口径）。
        // 以前这一行在 detect() 之后，等于让检测看整幅 320x240：背景里的墙/椅子/红白立柱
        // 会被当成锥桶或红区，而人看的是裁剪后的画面 → 框就"凭空"出现在赛道上。
        const int raw_crop_now = std::clamp(gcs::tuning.raw_crop_top.load(), 0, kFrameHeight - 1);
        hsv_detector.p.red_area_max = gcs::tuning.red_area_max.load();
        hsv_detector.p.red_box_area_max = gcs::tuning.red_box_area_max.load();
        // 贴纸门限每帧刷新，现场可以 /set 在线放宽/收紧，不用重编（v3.2）
        hsv_detector.p.area_min = gcs::tuning.sticker_area_min.load();
        hsv_detector.p.axis_min = static_cast<float>(gcs::tuning.sticker_axis_min.load());
        // 2026-12-02 面积-远近自洽闸：远处的大块（环岛中心岛）不算贴纸。
        // 现场 A/B 时 /set?sticker_far_area_max=0 立刻回到旧行为，不用重编。
        hsv_detector.p.far_row = gcs::tuning.sticker_far_row.load();
        hsv_detector.p.far_area_max = gcs::tuning.sticker_far_area_max.load();
        // ⑥ 色相无关检测（v3.3）：默认关。打开后检测层 + 矫正层一起放宽到 H[26,160]
        // （排除橙红），这样黄/绿/青/紫底的牌也能检出；锥桶(H≈12)/红区(H≈0) 不会漏进来。
        // 两边必须同一个开关：只放开检测层，Rectifier 内部还是蓝门限，会卡在矫正那一步。
        const bool sticker_agnostic = gcs::tuning.sticker_hue_agnostic.load() != 0;
        digit::hue_agnostic_enabled().store(sticker_agnostic);
        if (sticker_agnostic) {
            hsv_detector.p.h_lo = digit::agnostic_h_lo_ref();   // 26
            hsv_detector.p.h_hi = digit::agnostic_h_hi_ref();   // 160
            hsv_detector.p.s_min = std::clamp(
                static_cast<int>(gcs::tuning.sticker_agnostic_s_min.load()), 20, 200);
        } else {
            hsv_detector.p.h_lo = 95;    // 保持原蓝色门限
            hsv_detector.p.h_hi = 150;
            hsv_detector.p.s_min = 40;
        }
        // 模式变化时打一行，现场开/关 ⑥ 时能立刻确认生效（只在切换那一帧打）
        static int agnostic_last = -1;
        if (agnostic_last != (sticker_agnostic ? 1 : 0)) {
            cout << "TARGET: 贴纸色相模式 = "
                 << (sticker_agnostic ? "色相无关(排除橙红 H[26,160])" : "只认蓝 H[95,150]")
                 << "  S>=" << hsv_detector.p.s_min << endl;
            agnostic_last = sticker_agnostic ? 1 : 0;
        }
        hsv_detector.p.min_y = raw_crop_now;   // ← 检测只认裁剪线以下
        // 2026-12-02：目标检测可以隔帧跑（在线参数 det_stride；1=每帧，2=隔帧，3=每 3 帧）。
        // 为什么：板端实测 detect() = 12.2ms/帧，其中 CLOSE 11x11 3.2ms、锥桶+红区掩码 6.3ms、
        // cvtColor 1.5ms —— 全是**整帧图像处理**，砍单路或砍判据都只省 0.1~0.4ms，只有砍次数有效。
        // 目标位置晚 33ms 可以接受：数字标签本来就容忍 500ms 年龄，红区/锥桶是静态物体。
        // 默认 1（完全保持原行为）；现场 /set?det_stride=2 立刻就能看到 core1 掉 ~18%。
        {
            static int det_stride_cur = 1;
            const int want = std::max(1, gcs::tuning.det_stride.load());
            // stride 变了就立刻重算一帧，避免切档瞬间拿到很久以前的框
            if (want != det_stride_cur || frameCount % want == 0) {
                hsv_detector.detect(frame, det_result);
            }
            det_stride_cur = want;
        }

        // 相机裁剪线：在**原始图**上先把线以上抹黑（IPM 之后那片自然也是黑的），
        // 这样"裁相机图"和"裁俯视图"是两件独立的事：raw_crop_top 裁原图，roi_top 裁俯视图。
        // 注意：抹黑在检测之后，只影响后续道路掩码和 IPM，不影响上面的检测结果。
        if (raw_crop_now > 0) {
            frame.rowRange(0, raw_crop_now).setTo(Scalar(0, 0, 0));
        }

        // 黄线检测隔帧跑（停车线是静止目标），这里要先算出来：它决定了本帧要不要留原图。
        const bool run_yellow_now = (frameCount & 1) == 0;
        // 原始帧只在"真的有人要"时才留（未逆透视、未绘制）：
        //   8083 原图流这一帧要推 / /preview.jpg 刚被请求过（300ms 内）/ 黄线检测这一帧要跑。
        // 原来是无条件 clone 一次 230KB，没人看流时纯属白拷。
        const bool raw_push_now = (frameCount % 3) == 0 && raw_streamer.hasClient();
        // 8083 要不要带绘制（v2.9.1）：raw_stream_draw=1 时推与 8080 同一套叠加（框/HUD），
        // 录像里能直接看到检测结果；=0 时推干净俯视图。只影响推哪一份图。
        const bool raw_draw_now = raw_push_now && gcs::tuning.raw_stream_draw.load() != 0;
        const bool raw_needed_now = run_yellow_now || raw_push_now ||
            (gcs::steady_now_ms() - gcs::raw_frame_wanted_ms.load(
                 std::memory_order_relaxed)) < 300;
        Mat raw_view;
        // 8083 推"逆透视俯视图"时用这一份（未绘制，录像里不该有 HUD）。
        // 关掉（raw_stream_ipm=0）或这一帧不做逆透视时留空，退回 raw_view。
        Mat ipm_view;
        // 8083 带绘制的版本（raw_stream_draw=1）：
        //   - raw_stream_ipm=1 → 与 8080 同一套叠加（俯视图）
        //   - raw_stream_ipm=0 → 在**原图坐标**上直接画检测框（零投影、零畸变）
        Mat ipm_draw_view;
        Mat raw_draw_view;
        if (raw_needed_now) {
            // 注意：raw_view 里已经带上相机裁剪的黑边，上位机看到的裁剪效果和板端一致
            raw_view = frame.clone();
            std::lock_guard<std::mutex> lock(gcs::raw_mutex);
            gcs::raw_frame = raw_view;   // 共享只读数据，控制线程取用时会 clone
        }
        // 逆透视：开启后整条识别流水线都在俯视图上跑（关闭时与原来完全一致）
        // 每帧只跑一次整数查表重采样（表在 ipm_map.hpp 里随标定一次性生成）
        bool ipm_warped = false;
        Mat ipm_h;
        FrameTiming timing;
        {
            Mat warped;
            const auto ipm_started = SteadyClock::now();
            if (gcs::ipm_apply(frame, warped)) {
                frame = warped;
                gcs::ipm_copy_h(ipm_h);   // 8080 判定叠加要把原图坐标的框投到俯视图上
                ipm_warped = true;
                // 8083「原图」流默认改推俯视图（现场：录像要看车看到的赛道，不看歪的原图）。
                // 只在"这一帧真要推 8083 且开关为俯视"时 clone，没人看流就没有开销；
                // 必须在任何绘制之前留，否则录像里会带 HUD。
                if (raw_push_now && gcs::tuning.raw_stream_ipm.load() != 0) {
                    ipm_view = frame.clone();
                }
            }
            timing.ipm = ms_since(ipm_started);
        }
        // 本帧生效的运行时参数（上位机 /set 立即生效）
        const int roi_top_now = gcs::tuning.roi_top.load();
        // 没做逆透视时，raw_crop_top 以上已经被抹成纯黑：识别 ROI 至少从裁剪线开始，
        // 不然那几十行黑像素照样要过一遍分带 Otsu / 形态学 / 连通域（纯浪费）。
        // 实测 Zero 2W、320x240、30fps：capture_cv 单核占用 53.8% → 43.9%。
        // 开了逆透视后 raw_crop_top 的黑区会被压到画面下半部，所以那时仍按 roi_top 走。
        const int roi_top_effective = ipm_warped
            ? roi_top_now
            : std::clamp(std::max(roi_top_now, raw_crop_now), 0, kFrameHeight - 2);

        // 车况（本帧控制要用）——先取一次，detect 之后不再重复加锁
        double car_speed = 0.0;
        {
            std::lock_guard<std::mutex> lock(gcs::car_mutex);
            car_speed = gcs::car.speed;
        }

        TrackEdges edges;
        // 本帧的掩码/中线参数快照：detect 和 8081 画轮廓都用同一份，
        // 保证「画出来的边界」和「算中线用的边界」是同一组阈值。
        const trackmsg::RoadParams road_params = road_params_from_tuning();
        const bool detected =
            tracker.detect(frame, previous_edges, edges, roi_top_effective, road_params);
        timing.mask = tracker.last_ms_mask();
        timing.center = tracker.last_ms_center();
        tracker.last_mask_breakdown(timing.mask_colour, timing.mask_otsu,
                                    timing.mask_cc, timing.mask_hole);
        // ---- 拐点检测（modules/corner_detect.hpp）----
        // 普通档：左右各一条边线，每帧一次；结果过 Tracker 帧间确认后才置 valid。
        // 拐点只做观测/显示/上报，控制律和最终停车（end_stop 全宽窗口）都不依赖它。
        {
            const auto corner_started = SteadyClock::now();
            const corner_detect::Result raw_corners =
                corner_detect::detect(edges.left, edges.right, corner_config_from_tuning(false));
            corner_track_left.set_config(corner_track_config_from_tuning(false));
            corner_track_right.set_config(corner_track_config_from_tuning(false));
            const corner_detect::TrackOutput left_out = corner_track_left.update(raw_corners.left);
            const corner_detect::TrackOutput right_out = corner_track_right.update(raw_corners.right);
            edges.corners.left = to_trackmsg_corner(left_out.corner, corner_confirmed(left_out.status));
            edges.corners.right = to_trackmsg_corner(right_out.corner, corner_confirmed(right_out.status));
            edges.corner_status[0] = static_cast<int>(left_out.status);
            edges.corner_status[1] = static_cast<int>(right_out.status);
            edges.corner_roi.x = 0;
            edges.corner_roi.y = roi_top_effective;
            edges.corner_roi.w = frame.cols;
            edges.corner_roi.h = std::max(0, frame.rows - roi_top_effective);
            timing.corner = ms_since(corner_started);
        }
        // ---- 左侧黑块 Γ 折角（modules/left_corner.hpp，2026-12-01）----
        // 岔道口左侧黑块的"上边缘 + 右边缘"折角。拟合路对水平上边缘是数学上无解的
        // （逐行一个点 + 8px/行限幅），这里直接在掩码上量两条边再求交。
        // 纯观测：结果只进 8081 洋红点和 /state.left_corner，不进控制律、不改 roundabout 门限。
        // edges.mask 是 ROI 尺寸且 255=路面/0=黑块，所以 y 要加 roi_top 才是整图坐标。
        {
            const auto lbc_started = SteadyClock::now();
            edges.left_block_corner = trackmsg::Corner{};
            if (!edges.mask.empty() && edges.mask.type() == CV_8UC1) {
                const left_corner::Corner lc = left_block_det.update(
                    edges.mask.data, edges.mask.rows, edges.mask.cols,
                    static_cast<int>(edges.mask.step));
                if (lc.valid) {
                    edges.left_block_corner.valid = true;
                    edges.left_block_corner.x = static_cast<int>(std::lround(lc.x));
                    edges.left_block_corner.y =
                        static_cast<int>(std::lround(lc.y)) + roi_top_effective;
                    edges.left_block_corner.turn_deg = lc.bend_deg;
                    edges.left_block_corner.tangent_deg = lc.top_tilt_deg;
                    edges.left_block_corner.coverage = lc.v_ratio;
                }
                // v2 诊断（2026-12-01 晚）：这一帧卡在哪条守卫 / 命中哪个窗口 / 窄窗怎么挂的，
                // 无论命不命中都带给 /state.left_corner.{rej,win,rejn}，现场不用重编译就能定位。
                edges.left_block_corner.reject_code = lc.reject;
                edges.left_block_corner.win_cols = lc.x_half_used;
                edges.left_block_corner.reject_narrow_code = lc.reject_narrow;
            } else {
                left_block_det.reset();
            }
            timing.corner += ms_since(lbc_started);
        }
        // ---- 右上黑块"向下楔形尖角"（modules/right_tip.hpp，2026-12-01）----
        // 画面右上那块黑区的向下尖点：左臂近垂直、右臂斜向上（−37°），实测转角约 121°。
        // 和左折角是两种结构，判据也换了：这里找"每列最下黑像素的局部最大"当尖点。
        // 同样纯观测：只进 8081 青色圈和 /state.right_tip，不进控制律。
        {
            const auto rt_started = SteadyClock::now();
            edges.right_tip_corner = trackmsg::Corner{};
            if (!edges.mask.empty() && edges.mask.type() == CV_8UC1) {
                const right_tip::Corner rt = right_tip_det.update(
                    edges.mask.data, edges.mask.rows, edges.mask.cols,
                    static_cast<int>(edges.mask.step));
                if (rt.valid) {
                    edges.right_tip_corner.valid = true;
                    edges.right_tip_corner.x = static_cast<int>(std::lround(rt.x));
                    edges.right_tip_corner.y =
                        static_cast<int>(std::lround(rt.y)) + roi_top_effective;
                    edges.right_tip_corner.turn_deg = rt.turn_deg;
                    edges.right_tip_corner.tangent_deg = rt.left_tilt_deg;
                    edges.right_tip_corner.coverage = rt.right_slope_deg;
                }
            } else {
                right_tip_det.reset();
            }
            timing.corner += ms_since(rt_started);
        }
        // ---- 环岛 / 岔道地图状态机（modules/roundabout.hpp）----
        // 纯观测：只用下位机速度/脉冲/偏航 + 本帧拐点，不参与控制律。
        // 速度过门限后锁存脉冲基线 → 窗口 1 判圆环/岔道 → 圆环再走 两段偏航 + 窗口 2。
        // 本帧环岛给出的单边口径：先只记下来，等红区避让判完再统一交给 tracker（红区优先）。
        int round_single_side = 0;
        // 本帧环岛状态机处于哪一段（roundabout::State 的整数形式）。
        // v2.6：数字决策的"冻结/渐入"只在环岛 1（kRound1）/环岛 2（kRound2）内生效。
        int round_state_now = -1;
        // 本帧"从开始累计的左右轮平均脉冲"（最终停车门控用，见下面 end_stop 块）
        double start_pulses_now = 0.0;
        // 本帧实时航向（盲右弯兜底用；ra_in 在下面 {} 块内，外面存一份）
        double yaw_now_deg = 0.0;
        {
            roundabout::Input ra_in;
            {
                std::lock_guard<std::mutex> lock(gcs::car_mutex);
                ra_in.speed = gcs::car.speed;
                ra_in.pulse_l = gcs::car.pulse_l;
                ra_in.pulse_r = gcs::car.pulse_r;
                ra_in.yaw_deg = gcs::car.yaw;
                ra_in.gyro_dps = gcs::car.gyro;   // z 轴角速度：yaw_source=1 时用它积分
            }
            yaw_now_deg = ra_in.yaw_deg;   // 存到外层供盲右弯用
            // 陀螺积分需要本帧时间步：用两帧之间的实测间隔，异常时夹到 [5ms, 100ms]
            static SteadyClock::time_point ra_prev_time{};
            {
                const auto ra_now = SteadyClock::now();
                double ra_dt = (ra_prev_time == SteadyClock::time_point{})
                    ? (1.0 / 30.0)
                    : std::chrono::duration<double>(ra_now - ra_prev_time).count();
                ra_prev_time = ra_now;
                ra_in.dt_s = std::clamp(ra_dt, 0.005, 0.1);
            }
            ra_in.left_valid = edges.corners.left.valid != 0;
            ra_in.left_turn_deg = edges.corners.left.turn_deg;
            ra_in.right_valid = edges.corners.right.valid != 0;
            ra_in.right_turn_deg = edges.corners.right.turn_deg;
            // 工作边判据：看本帧中线实际用了哪条边（状态机在累计角到 80° 时据此锁定单边）
            ra_in.left_edge_used = edges.used_left != 0;
            ra_in.right_edge_used = edges.used_right != 0;
            roundabout_sm.set_config(roundabout_config_from_tuning());
            roundabout_sm.update(ra_in);
            // 单边循迹：状态机说当前该用哪条边（-1 左单边 / +1 右单边 / 0 双边），
            // 下一帧 detect() 里的逐行布线就按它强制单边（另一侧按车道宽推）。
            // 红区避让窗口优先级更高：这里先存着，等红区块判完再统一下发。
            const roundabout::Output& ra_out = roundabout_sm.snapshot();
            round_single_side = ra_out.single_side;
            round_state_now = static_cast<int>(ra_out.state);
            // 起点里程（最终停车门控）：和环岛状态机同一个"开始"口径（速度达标点锁基线）。
            // 发车（0x07）→ 重新起算；下位机重新上电（脉冲回退）由 StartOdometer 内部处理。
            const unsigned start_seq = gcs::start_command_seq.load(std::memory_order_relaxed);
            if (start_seq != start_cmd_seen) {
                start_cmd_seen = start_seq;
                start_odometer.reset();
            }
            start_pulses_now = start_odometer.update(
                ra_in.speed, ra_in.pulse_l, ra_in.pulse_r,
                gcs::tuning.round_start_speed.load(), gcs::tuning.round_start_frames.load());
            // ---- 转弯类型识别（modules/turn_class.hpp，2026-11-30 晚定稿）----
            // 口径：**只在岔道地图里 + 起点里程到 L1 之后**才判，而且**只判两类**
            // （直角 70~110°、大弯道 ≥145°；缓弯/S弯/直道一律不报）。
            //   · 地图条件：roundabout 判出 kFork 才放行（判成圆环的那一场整块不判）；
            //   · 里程条件：起点里程（start_odometer，和最终停车 70000 同一把尺子）≥ L1。
            //     不能用状态机的 d1 —— 岔道一判出它就 DONE，d1 冻结在 ~8000，永远到不了 31000。
            {
                trackmsg::TurnClassParams tp;
                tp.enable = gcs::tuning.turn_enable.load() != 0;
                tp.require_fork = gcs::tuning.turn_require_fork.load() != 0;
                tp.unlock_pulses = gcs::tuning.turn_unlock_pulses.load();
                tp.yaw_source = gcs::tuning.turn_yaw_source.load();
                tp.min_speed = gcs::tuning.turn_min_speed.load();
                tp.yaw_deadband_deg = gcs::tuning.turn_yaw_deadband.load();
                tp.yaw_jump_max_deg = gcs::tuning.turn_yaw_jump_max.load();
                tp.release_frames = gcs::tuning.turn_release_frames.load();
                tp.release_ds_pulses = gcs::tuning.turn_release_ds.load();
                tp.min_ds_pulses = gcs::tuning.turn_min_ds.load();
                tp.min_dpsi_deg = gcs::tuning.turn_min_dpsi.load();
                tp.straight_min_ds_pulses = gcs::tuning.turn_straight_min_ds.load();
                tp.straight_max_deg = gcs::tuning.turn_straight_max.load();
                tp.right_angle_min_deg = gcs::tuning.turn_right_angle_min.load();
                tp.right_angle_max_deg = gcs::tuning.turn_right_angle_max.load();
                tp.big_curve_min_deg = gcs::tuning.turn_big_curve_min.load();
                tp.big_curve_max_deg = gcs::tuning.turn_big_curve_max.load();
                tp.s_ratio = gcs::tuning.turn_s_ratio.load();
                tp.confirm_frames = gcs::tuning.turn_confirm_frames.load();
                tp.hold_frames = gcs::tuning.turn_hold_frames.load();
                tp.early_deg = gcs::tuning.turn_early_deg.load();

                trackmsg::TurnClassInput tin;
                tin.speed = ra_in.speed;
                tin.pulse_l = ra_in.pulse_l;
                tin.pulse_r = ra_in.pulse_r;
                tin.yaw_deg = ra_in.yaw_deg;
                tin.gyro_dps = ra_in.gyro_dps;
                tin.dt_s = ra_in.dt_s;
                tin.map_kind = static_cast<int>(ra_out.map);      // 0 unknown / 1 circle / 2 fork
                tin.mileage_pulses = start_pulses_now;            // 起点里程（同最终停车口径）
                turn_classer.update(tin, tp);
                const auto& ts = turn_classer.state();
                const int kind_now = static_cast<int>(ts.kind);
                if (ts.unlocked != turn_prev_unlocked) {
                    turn_prev_unlocked = ts.unlocked;
                    cout << "  Turn: " << (ts.unlocked ? "unlock" : "lock")
                         << " 里程=" << std::fixed << std::setprecision(0) << ts.mileage
                         << " / " << tp.unlock_pulses
                         << " 地图=" << (tin.map_kind == trackmsg::kMapFork ? "岔道"
                                          : (tin.map_kind == trackmsg::kMapCircle ? "圆环" : "未判"))
                         << std::setprecision(6) << endl;
                }
                if (kind_now != turn_prev_kind) {
                    turn_prev_kind = kind_now;
                    const auto& seg = turn_classer.last_segment();
                    cout << "  Turn: " << trackmsg::turn_kind_cn(ts.kind)
                         << " (" << trackmsg::turn_kind_name(ts.kind) << ")"
                         << " dpsi=" << std::fixed << std::setprecision(1) << seg.dpsi_deg
                         << "° abs=" << seg.abs_dpsi_deg
                         << " ds=" << std::setprecision(0) << seg.ds_turn_pulses
                         << " r=" << std::setprecision(1) << seg.r_pulse << " 脉冲/°"
                         << " flips=" << seg.flips
                         << " @" << std::setprecision(0) << seg.mileage
                         << std::setprecision(6) << endl;
                }
            }
        }
        // 黄线停车检测跑在**原图**上（raw_view，已经裁过黑边）：整段可见路面里找黄色，
        // 不套道路掩码、不依赖逆透视标定——换标定不会再把停车线挤出搜索窗。
        // 停车线是静止目标，没必要 30fps 全算：隔帧检测、中间帧沿用上次结果（实测 2.5ms → 1.3ms）。
        // run_yellow_now 在上面决定要不要留 raw_view 时已经算过。
        static yellow_line::Result last_measured_yellow;
        bool yellow_fresh = false;   // 本帧是否真的跑了黄线检测（隔帧检测，中间帧沿用上次结果）
        if (run_yellow_now && !raw_view.empty()) {
            const auto yellow_started = SteadyClock::now();
            last_measured_yellow = yellow_line::detect(raw_view, raw_crop_now, kFrameHeight);
            timing.yel = ms_since(yellow_started);
            yellow_fresh = true;
        }
        const yellow_line::Result& measured_yellow_line = last_measured_yellow;

        // 黄线停车状态机：稳定识别 -> 完全丢失（连续 2 个"真实检测"都看不到）-> 请求停车。
        // 中间帧（缓存结果）不参与丢失计数；触发后状态机自己复位 + 进 2s 冷却（不等 0x12）。
        const bool request_stop = stop_detector.update(measured_yellow_line, yellow_fresh);

        // ---- 赛道到头停车：用「路上边缘线」实时判定（m05102 定稿，拐点武装已删除）----
        // 观察窗口固定整幅宽度（end_stop 构造时即 ARMED），每帧在掩码里找
        // “第一行白占比达标”的行 = 上边缘（墙根）；上边缘压到 stop_top_row 连续 confirm 帧、
        // 或窗口里连续 gone 帧没路、或整幅全黑 → 最终停车（锁死到重启）。
        // 2026-11-29 现场追加「起点里程」门控：从开始（发车后速度达标点）累计的左右轮平均
        // 脉冲到 stop_final_min_pulses（默认 70000）才允许真的停；之前视觉条件满足也照常检测、
        // 上报，但不发 0x03 —— 防止起步/岔道口/环岛口路面短暂断开把车锁死在半路。
        const int stop_final_min_pulses = gcs::tuning.stop_final_min_pulses.load();
        const bool final_stop_gate_open =
            stop_final_min_pulses <= 0 ||
            (start_odometer.latched() &&
             start_pulses_now >= static_cast<double>(stop_final_min_pulses));
        if (!edges.mask.empty() && edges.mask.cols == frame.cols) {
            end_stop.set_config(end_stop_config_from_tuning());
            const bool was_stopped = end_stop.stopped();
            const int prev_top = end_stop.top();
            // 整幅白占比每帧都算：既给“画面全黑”判据，也上报 /state.stop.white
            const double mask_white_ratio =
                edges.mask.total() > 0
                    ? static_cast<double>(countNonZero(edges.mask)) /
                          static_cast<double>(edges.mask.total())
                    : 0.0;
            edges.stop_white = mask_white_ratio;
            if (!was_stopped) {
                const int rows = edges.mask.rows;
                const int xa = std::clamp(end_stop.band_x0(), 0, edges.mask.cols - 1);
                const int xb = std::clamp(end_stop.band_x1(), 0, edges.mask.cols - 1);
                // 复用缓冲，避免每帧分配（190 行 × int）
                static std::vector<int> band_white;
                if (static_cast<int>(band_white.size()) != rows) band_white.resize(rows);
                int road_cols = 0;
                if (xb >= xa && rows > 0) {
                    const Mat band = edges.mask(Rect(xa, 0, xb - xa + 1, rows));
                    static Mat row_sum;
                    static Mat col_sum;
                    // 一次遍历拿行列两个投影：行和 = 该行白像素数，列和 = 该列白像素数
                    reduce(band, row_sum, 1, REDUCE_SUM, CV_32S);
                    reduce(band, col_sum, 0, REDUCE_SUM, CV_32S);
                    // 补钉 A：分母用"路列数"。列白占比达标的列才算路，
                    // 斜窄路只占窗口一部分时行占比不再被黑区压低。
                    const int col_need = std::max(1, static_cast<int>(std::ceil(
                        end_stop.config().col_white_ratio * rows)));
                    for (int c = 0; c < band.cols; ++c) {
                        if (col_sum.at<int>(0, c) / 255 >= col_need) ++road_cols;
                    }
                    const int* rs = row_sum.ptr<int>();
                    for (int r = 0; r < rows; ++r) band_white[r] = rs[r] / 255;
                } else {
                    std::fill(band_white.begin(), band_white.end(), 0);
                }
                const bool stopped_now =
                    end_stop.update(rows, roi_top_effective, band_white.data(), road_cols,
                                    mask_white_ratio, final_stop_gate_open);
                if (stopped_now && !was_stopped) {
                    cout << "  End stop: top=" << end_stop.top() << " band=[" << end_stop.band_x0()
                         << ".." << end_stop.band_x1() << "] miss=" << end_stop.miss()
                         << " black=" << end_stop.black_frames()
                         << " confirm=" << end_stop.confirm() << " enc="
                         << static_cast<long long>(std::lround(start_pulses_now))
                         << "/" << stop_final_min_pulses << " -> stop" << endl;
                } else if (!stopped_now && end_stop.top() != prev_top &&
                           (frameCount % 3) == 0) {
                    cout << "  End stop track: top=" << end_stop.top() << " band=["
                         << end_stop.band_x0() << ".." << end_stop.band_x1()
                         << "] cols=" << end_stop.road_cols()
                         << " black=" << end_stop.black_frames()
                         << " confirm=" << end_stop.confirm() << " miss=" << end_stop.miss()
                         << " enc=" << static_cast<long long>(std::lround(start_pulses_now))
                         << "/" << stop_final_min_pulses << endl;
                } else if (!stopped_now && (frameCount % 60) == 0) {
                    // 每秒打一次白占比：现场调 stop_black_ratio 就看这一行
                    cout << "  End stop wait(black): white=" << std::fixed << std::setprecision(4)
                         << mask_white_ratio << " seen=" << (end_stop.seen_road() ? 1 : 0)
                         << " black=" << end_stop.black_frames() << " need<="
                         << std::setprecision(4) << end_stop.config().all_black_ratio << endl;
                }
                // 视觉到头条件已经满足、但起点里程门控没放行：明确打一行，现场好区分
                // "没到头" 和 "到头了但里程没到所以不停"。
                if (!stopped_now && end_stop.blocked() && (frameCount % 15) == 0) {
                    cout << "  Final stop BLOCKED by start odometer: enc="
                         << static_cast<long long>(std::lround(start_pulses_now)) << "/"
                         << stop_final_min_pulses
                         << " started=" << (start_odometer.latched() ? 1 : 0)
                         << " top=" << end_stop.top() << " black=" << end_stop.black_frames()
                         << " miss=" << end_stop.miss() << endl;
                }
            }
            edges.stop_state = static_cast<int>(end_stop.state());
            edges.stop_locked = end_stop.armed() ? 1 : 0;
            edges.stop_line_x0 = end_stop.band_x0();
            edges.stop_line_x1 = end_stop.band_x1();
            edges.stop_line_y = end_stop.top();
            edges.stop_active = end_stop.stopped() ? 1 : 0;
            edges.stop_confirm = end_stop.confirm();
            edges.stop_miss = end_stop.miss();
            edges.stop_black = end_stop.black_frames();
            edges.stop_cols = end_stop.road_cols();
            edges.stop_seen_road = end_stop.seen_road() ? 1 : 0;
            // 起点里程门控（/state.stop.blocked/gate/enc/need；8081 HUD 显示"等里程"）
            edges.stop_blocked = end_stop.blocked() ? 1 : 0;
            edges.stop_gate = final_stop_gate_open ? 1 : 0;
            edges.stop_pulses = start_pulses_now;
            edges.stop_pulses_need = stop_final_min_pulses;
            edges.stop_started = start_odometer.latched() ? 1 : 0;
        }

        // ---- 严格档拐点（只算左边界）----
        // 给最终停车/岔道这类"认错就把车停错位置"的用途留一路更保守的观测：
        // 转角/支撑都更严、三个尺度必须齐票、帧间要连续 3 帧。
        // 停车已经触发就不再算（省 CPU），/state 里保留最后一帧的值。
        // corner_strict_enable=0 可整块关掉（只留普通档）：拐点目前不参与控制/停车，
        // 严格档只是给岔道/停车判定预留的更保守观测。
        if (gcs::tuning.corner_strict_enable.load() != 0 && !end_stop.stopped()) {
            const auto corner_strict_started = SteadyClock::now();
            stop_corner_track.set_config(corner_track_config_from_tuning(true));
            const corner_detect::Corner stop_raw =
                corner_detect::detect_side(edges.left, corner_config_from_tuning(true));
            const corner_detect::TrackOutput stop_out = stop_corner_track.update(stop_raw);
            edges.stop_corner = to_trackmsg_corner(stop_out.corner, corner_confirmed(stop_out.status));
            edges.stop_corner_status = static_cast<int>(stop_out.status);
            edges.stop_corner_x = edges.stop_corner.x;
            edges.stop_corner_y = edges.stop_corner.y;
            edges.stop_corner_turn = edges.stop_corner.turn_deg;
            timing.corner += ms_since(corner_strict_started);
        }

        // 中线模块的两个可调量每帧注入一次（原来在函数体里直接读全局表）
        centerline::Params cl_params;
        cl_params.max_extrapolation_rows = gcs::tuning.max_extrapolation_rows.load();
        cl_params.max_frame_to_frame_step = gcs::tuning.max_frame_to_frame_step.load();

        if (detected) {
            // 中线 = 逐行选段的中点
            //      → 帧间时间滤波 → 行内限幅+中值+局部（Savitzky-Golay 二次）拟合。
            vector<Point> filtered_center = centerline::smooth_center_path(
                edges.center, previous_filtered_center, frame.cols,
                gcs::tuning.temporal_alpha.load(), cl_params);
            if (!filtered_center.empty()) {
                edges.center = centerline::smooth_center_series(
                    filtered_center, kCenterRowJumpLimit, kCenterFitWindow);
                previous_filtered_center = edges.center;
            }
            // 下一帧 track_center 只读 previous_edges.center 做搜索先验，
            // 整份 TrackEdges 拷过去（mask 一整个 Mat + 三组边沿点）纯属浪费。
            previous_edges.center = edges.center;
        }
        // 8080 只推"干净的逆透视画面"：不画 HUD、不画边沿/中线。
        // 赛道中线仍要算：近端/前视取点都要从它上面取，只是不画出来
        const int y_near = gcs::tuning.near_offset_y.load();
        const int y_far_limit = std::max(
            gcs::tuning.feedforward_y.load(), gcs::tuning.roi_top.load() + 8);
        // 前视行随车速动态变化；该行取不到时回退到有效行里最远的一条，
        // 远端项不会再因为固定行失效而整项消失
        const int y_look = trackmsg::dynamic_lookahead_row(
            y_near, y_far_limit, gcs::tuning.roi_top.load(), car_speed,
            gcs::tuning.lookahead_base.load(), gcs::tuning.lookahead_speed.load());
        const vector<Point> center_route =
            centerline::make_center_route(edges.center, frame.cols, frame.rows, y_look, cl_params);

        int near_center_x = 0;
        int near_center_y = y_near;
        int look_center_x = 0;
        int look_center_y = y_look;
        // 取点从红线本身取，保证点和线永远一致
        const bool near_valid = centerline::route_x_at(center_route, y_near, near_center_x, &near_center_y);
        // 远端点：先按动态前视行取；中线提前出画（急弯里很常见）就退到"有效行里最远的那条"。
        // 这条退路是角度律的关键：点退到画面边缘时方位角就是最大的，正好给出"打到边"的力度，
        // 而不是像旧的拟合律那样远端一失效、前馈项直接归零。
        bool far_valid = centerline::route_x_at(center_route, y_look, look_center_x, &look_center_y);
        if (!far_valid && !center_route.empty() && center_route.back().y <= y_near - 5) {
            look_center_x = center_route.back().x;
            look_center_y = center_route.back().y;
            far_valid = true;
        }

        // ---- 数字识别结果：取 worker 最近算完的一份（带输入帧的采集时刻） ----
        // 链路不可用（CNN 没加载 / 没开逆透视）时必须清空旧结论，否则旧观测会一直续命。
        const bool digit_scan_ready = digit_ok && ipm_warped && !ipm_h.empty();
        if (digit_scan_ready) {
            digit_worker.take(digit_scan);   // 没新结果就沿用上一份，年龄门限兜住
        } else {
            digit_scan = trackmsg::DigitScanResult{};
        }

        // ---- 数字大小决策：把整条中线朝"数字更大的贴纸"平移，但不越出赛道边沿 ----
        // 用的是 worker 最近算完的一份识别结果，带采集时刻；年龄由 digit_target 门限把关。
        // 2026-12-02：把上位机可调的 TTA 参数同步给数字链路（在线 /set 立即生效）
        digit::tta_enable_ref().store(gcs::tuning.digit_tta_enable.load() != 0);
        digit::tta_lo_ref().store(static_cast<float>(gcs::tuning.digit_tta_lo.load()));
        digit::tta_hi_ref().store(static_cast<float>(gcs::tuning.digit_tta_hi.load()));
        digit::accept_prob_ref().store(
            static_cast<float>(gcs::tuning.digit_accept_prob.load()));

        trackmsg::DigitTargetParams dt_params;
        dt_params.enable = gcs::tuning.digit_follow_enable.load() != 0;
        dt_params.alpha = gcs::tuning.digit_follow_alpha.load();
        dt_params.edge_margin = gcs::tuning.digit_edge_margin.load();
        dt_params.hold_ms = gcs::tuning.digit_hold_ms.load();
        dt_params.switch_hysteresis = gcs::tuning.digit_switch_hysteresis.load();
        dt_params.max_obs_age_ms = gcs::tuning.digit_max_obs_age_ms.load();
        // v2.8（2026-11-29）：锁定行。目标走到这一行以下就定案，之后只跟位置不改判。
        // 0 = 关掉（回到 v3.2 的"每帧都能改判"）。
        dt_params.commit_row = gcs::tuning.digit_commit_row.load();
        // v3.1（2026-11-26）：**位置用本帧检测、标签用 worker 的旧结果**。
        // 旧做法整条观测（含 x/y）都是 worker 那一帧的，最多早 150ms；弯道里车在转，
        // 旧坐标会偏到贴纸旁边（圆环/岔道入口最明显）。检测每帧都在跑，把"当前帧贴纸
        // 位置"和"最近一次识别出的标签"配对，位置延迟就从 ~150ms 降到 0。
        //
        // v3.2（2026-11-27）：配对改成**全局最近优先、一对一**（modules/digit_target.hpp
        // 的 assign_labels_nearest）。原来是"按检测框顺序、遇到容差内第一个旧标签就抢"，
        // 结果跟顺序有关：新出现的一张贴纸可能先把旧贴纸的标签抢走（两张挨着时尤其明显），
        // 决策层于是拿到错的数字。容差仍按框大小缩放，但封了顶，不吸隔壁车道的标签。
        digit_obs.clear();
        if (digit_scan_ready) {
            const int label_count = std::min(static_cast<int>(digit_scan.items.size()), 16);

            // 1) 本帧贴纸：俯视图中心 + 俯视图尺度（把框的两个角投过去量）
            std::vector<trackmsg::LabelPos> cur_pos;
            cur_pos.reserve(det_result.items.size());
            for (const target::Det& d : det_result.items) {
                if (d.cls != target::kSticker) continue;
                cv::Point2f centre(d.box.x + d.box.width * 0.5f,
                                   d.box.y + d.box.height * 0.5f);
                if (d.has_ell) centre = d.ell.center;   // 椭圆心 = 贴地位置
                if (!std::isfinite(centre.x) || !std::isfinite(centre.y)) continue;
                std::vector<cv::Point2f> pts{
                    centre,
                    cv::Point2f(d.box.x + static_cast<float>(d.box.width),
                                d.box.y + static_cast<float>(d.box.height))};
                cv::perspectiveTransform(pts, pts, ipm_h);
                if (!std::isfinite(pts[0].x) || !std::isfinite(pts[0].y)) continue;
                const float size = std::max(std::fabs(pts[1].x - pts[0].x),
                                            std::fabs(pts[1].y - pts[0].y));
                trackmsg::LabelPos lp;
                lp.x = pts[0].x;
                lp.y = pts[0].y;
                lp.size = size;
                cur_pos.push_back(lp);
            }

            // 2) 旧标签（worker 帧，坐标本来就是俯视图）
            std::vector<trackmsg::LabelPos> old_pos;
            old_pos.reserve(static_cast<std::size_t>(label_count));
            for (int i = 0; i < label_count; ++i) {
                const auto& dg = digit_scan.items[static_cast<std::size_t>(i)];
                trackmsg::LabelPos lp;
                lp.x = dg.aim.x;
                lp.y = dg.aim.y;
                lp.size = static_cast<float>(std::max(dg.box.width, dg.box.height));
                old_pos.push_back(lp);
            }

            // 3) 一对一配对后组装观测：位置/尺度取本帧，数字/概率/年龄取旧标签
            const std::vector<int> label_of =
                trackmsg::assign_labels_nearest(cur_pos, old_pos);
            for (std::size_t i = 0; i < cur_pos.size(); ++i) {
                const int label = label_of[i];
                trackmsg::DigitObs o;
                o.x = static_cast<int>(std::lround(cur_pos[i].x));   // ← 位置是本帧的
                o.y = static_cast<int>(std::lround(cur_pos[i].y));
                o.w = static_cast<int>(std::lround(cur_pos[i].size));  // 远近比较用本帧尺度
                o.h = o.w;
                if (label >= 0) {
                    const auto& dg = digit_scan.items[static_cast<std::size_t>(label)];
                    o.digit = dg.digit;
                    o.decided = dg.decided;
                    o.prob = dg.prob;
                    o.unreadable = dg.unreadable;   // v3.2 恢复：有牌但读不出（仍去压）
                    o.stamp_ms = digit_scan.stamp_ms;   // 标签年龄 = 识别帧的采集时刻
                } else {
                    // 本帧新出现、还没被识别过的贴纸：只占位，不参与选目标
                    o.stamp_ms = frame_stamp_ms;
                }
                digit_obs.push_back(o);
            }
            // 没配对上的旧标签**不再**补进来：旧坐标正是要消灭的东西。
            // 这帧漏检的贴纸交给 DigitTarget 自己的 hold（沿用上一帧位置、600ms 后放弃）。
        }
        {
            const std::int64_t now_dt = std::chrono::duration_cast<std::chrono::milliseconds>(
                                            SteadyClock::now().time_since_epoch())
                                            .count();
            // 两个时刻分开传：digit_scan.stamp_ms 是这批标签的采集时刻，now_dt 是现在。
            // hold_ms 量的是"目标真的多久没被看见"，不会被反复喂进来的旧观测续命。
            digit_target.update(digit_obs, digit_scan.stamp_ms, now_dt, dt_params);
        }
        // 取某一行"可行驶区间"：优先用本帧掩码现算（换标定、换路宽都不怕）；
        // 该行不在掩码里就退回"中线 ± 半车道宽"兜底。
        // v3.1：改成选**包含中线点**的那一段，不再取最宽段 —— 岔道口两条分支并排时，
        // 最宽段常常是另一条路，夹取边界和瞄准基准都会算到隔壁车道上。
        // split = 该行有两段都像样的路（岔道/圆环入口），调用方据此暂停数字瞄准。
        auto lane_bounds_at = [&](int y, int x_center, int& l, int& r,
                                  bool* split = nullptr) {
            if (split != nullptr) *split = false;
            const int my = y - roi_top_effective;
            if (!edges.mask.empty() && my >= 0 && my < edges.mask.rows) {
                std::vector<road_runs::Run> runs;
                road_runs::row_runs(edges.mask, my, std::max(12, frame.cols / 10), 0, runs);
                if (!runs.empty()) {
                    const road_runs::Run* pick = nullptr;
                    int best_dist = std::numeric_limits<int>::max();
                    for (const road_runs::Run& run : runs) {
                        const int dist = (x_center < run.left) ? (run.left - x_center)
                                       : (x_center > run.right) ? (x_center - run.right) : 0;
                        if (dist < best_dist) { best_dist = dist; pick = &run; }
                    }
                    if (pick != nullptr) {
                        l = pick->left;
                        r = pick->right;
                        if (split != nullptr && runs.size() >= 2) {
                            // 两段都够宽、且第二宽 >= 第一宽的一半 → 视为岔道
                            int w1 = 0, w2 = 0;
                            for (const road_runs::Run& run : runs) {
                                const int w = road_runs::run_width(run);
                                if (w > w1) { w2 = w1; w1 = w; }
                                else if (w > w2) { w2 = w; }
                            }
                            *split = (w2 >= 25 && w2 * 2 >= w1);
                        }
                        return true;
                    }
                }
            }
            const int half = std::max(12, edges.lane_width_px / 2);
            l = x_center - half;
            r = x_center + half;
            return false;
        };
        // 瞄准贴纸点：目标在远端之外 -> 换远端取点；在远端与近端之间 -> 换近端取点；
        // 已经到近端/身后 -> 只横向偏置近端点。alpha 仍是总强度，0 时整段不动。
        //
        // v2.5（2026-11-25）：注入改成"斜坡式"（modules/pick_ramp.hpp）。
        // 旧版是开关式：目标在时取点一步换成瞄准点，目标走完那一帧一步换回中线，
        // 命令带着整个横向偏移量弹回来 —— 走完贴纸瞬间要拐回去，弯道里最明显。
        // 现在目标在时渐入、没了渐出，x/y 一起渐变（旧版连 y 也会一步跳到贴纸行）。
        // 从来没有过目标时 PickRamp 原样放行，行为与旧版逐帧一致。
        constexpr double kInjSmooth = 0.30;   // 每帧向目标靠 30%（≈3 帧时间常数，~100ms）
        constexpr int kInjFadeFrames = 10;    // 目标消失后最多再渐出多少帧（~330ms）
        // 目标值默认就是基准取点：目标不在时斜坡把取点拉回这里
        trackmsg::PickRampInput want_pick;
        want_pick.near_x = near_center_x;
        want_pick.near_y = near_center_y;
        want_pick.far_x = look_center_x;
        want_pick.far_y = look_center_y;
        want_pick.near_valid = near_valid;
        want_pick.far_valid = far_valid;
        // v2.6（2026-11-29，环岛专项）：冻结 + 渐入这套逻辑**只在环岛 1/2 内**启用。
        // 直道、普通岔道的数字注入行为与之前逐帧一致，一点不动。
        const bool ring_digit_zone =
            round_state_now == static_cast<int>(roundabout::State::kRound1) ||
            round_state_now == static_cast<int>(roundabout::State::kRound2);
        pick_ramp.set_ease_resume(ring_digit_zone);
        digit_freeze_now = false;
        digit_ring_wait_now = false;
        digit_ring2_wait_now = false;
        digit_ring2_age_now = 0;
        if ((near_valid || far_valid) && digit_target.state().valid && dt_params.alpha > 0.0) {
            const auto& ts = digit_target.state();
            const int t_y = std::clamp(ts.y, 1, frame.rows - 2);
            int cx_at = ts.x;
            if (!centerline::route_x_at(center_route, t_y, cx_at)) {
                // 中线没铺到这一行（贴纸太远/太近）：用最近的一条有效行做参考
                cx_at = center_route.empty() ? frame.cols / 2 : center_route.back().x;
            }
            int ll = 0, rr = 0;
            bool split_row = false;
            lane_bounds_at(t_y, cx_at, ll, rr, &split_row);
            // v2.9（2026-11-29 现场定）：环岛 1/2 的牌"180 定案、200 才开始控制"。
            // 牌还在 200 行以上（更远）时这一帧**完全不注入** —— 让车先顺着环岛入口的线
            // 走进去，别在入口就横移把车带偏（内线就是被这个提前量压出来的）。
            // 数字该锁的早在 180 就锁好了，这里只是"先不动手"。
            const int ring_aim_row = gcs::tuning.digit_ring_aim_row.load();
            // v2.12（2026-11-30 现场定）：**环岛 2 单独一套** —— 不用行号门限，
            // 改成"牌完全消失（进入 hold）之后才压"。
            // 现场原因：环 2 这张牌靠后轮压，前轮还没过就横移会把车带到别处；
            // 等牌丢了、位置定格，再朝最后位置甩过去，后轮正好压上。
            //
            // v2.13（2026-11-30 现场定）：牌消失之后**再等一会儿**才动手。
            // 现场：v2.12 一丢牌就横移，还是"只压到脚" —— 画面下沿到车头有 ~30cm 盲区，
            // 牌"消失"时其实还在车头前面，此时横移就是前轮先蹭牌边，后轮过来时
            // 指令已经收回去。再等 digit_ring2_delay_ms（v3.3 起默认 220ms）才开始甩，落点往后推。
            //
            // v2.15（2026-11-30 现场定，改在 modules/ring2_gate.hpp）：等待改成"锁存丢牌时刻"。
            // 旧写法是 now - last_seen，牌在等待期里被看见**一帧**就把计时从 0 重算，
            // 现场 r2wait 忽 1 忽 0、r2d 掉回 0，800ms 的压牌窗口被吃掉。
            // 现在第一次进入 hold 就把时刻锁住，同一张牌再闪回来（位置差 ≤60px）只当噪声；
            // 真的换了一张牌（位置差 >60px）才重新等。目标失效/出环岛/关开关都清空。
            const int ring2_delay_ms = std::clamp(
                gcs::tuning.digit_ring2_delay_ms.load(), 0,
                std::max(0, dt_params.hold_ms - 100));
            trackmsg::Ring2GateParams ring2_params;
            ring2_params.enabled = gcs::tuning.digit_ring2_after_loss.load() != 0;
            ring2_params.delay_ms = ring2_delay_ms;
            ring2_params.reset_gap_px = 60;
            trackmsg::Ring2Input ring2_in;
            ring2_in.in_ring2 = round_state_now == static_cast<int>(roundabout::State::kRound2);
            ring2_in.target_valid = ts.valid;
            ring2_in.holding = ts.holding;
            ring2_in.x = ts.x;
            ring2_in.y = ts.y;
            ring2_in.now_ms = gcs::steady_now_ms();
            const trackmsg::Ring2Output ring2_out = ring2_gate.step(ring2_in, ring2_params);
            const bool ring2_after_loss = ring2_params.enabled && ring2_in.in_ring2;
            const bool ring2_wait = ring2_after_loss && ring2_out.wait;
            // r2d 的语义变了：不再是"距最后一次看见"，而是"距第一次丢牌"（锁存时刻）
            digit_ring2_age_now = ring2_after_loss ? ring2_out.age_ms : 0;
            const bool ring_aim_wait =
                ring2_wait ||
                (!ring2_after_loss && ring_digit_zone && ring_aim_row > 0 && ts.y < ring_aim_row);
            digit_ring_wait_now = ring_aim_wait;
            digit_ring2_wait_now = ring2_wait;
            if (ring_aim_wait) {
                // 冻结记忆作废：别把上一张牌的偏移带进环岛
                has_last_injected = false;
            }
            // 岔道/圆环入口：该行两段都像样的路，分不清贴纸属于哪一支 —— 本帧不瞄准，
            // 先让纯循迹稳住方向（PickRamp 会按渐出把手上的偏移收回去）。
            if (!split_row && !ring_aim_wait) {
                // v2.9（2026-11-25）：把"这一帧的横向平移量"同时加到**两个**取点上。
                // 旧版只换被瞄准的那一个点，另一个点留在中线上，于是远端项每帧都在把车
                // 往中线拉：稳态只走到瞄准点的 2/3，现场就是"只能擦边 / 车半头过去"。
                // 推导与实测数字见 README 第十九节。
                int shift_now = 0;
                // 注意：PickRampInput 的 x/y 是 double，这里必须按 double 挪
                auto push_row = [&](double& px, double py) {
                    int l = 0, r = 0;
                    lane_bounds_at(static_cast<int>(std::lround(py)),
                                   static_cast<int>(std::lround(px)), l, r);
                    const int lo = l + dt_params.edge_margin;
                    const int hi = r - dt_params.edge_margin;
                    int nx = static_cast<int>(std::lround(px)) + shift_now;
                    if (hi >= lo) nx = std::clamp(nx, lo, hi);
                    px = static_cast<double>(nx);
                };
                int aim_x = 0;
                if (digit_target.aim(ll, rr, dt_params, aim_x)) {
                    aim_x = static_cast<int>(std::lround(
                        cx_at + dt_params.alpha * (aim_x - cx_at)));
                    shift_now = aim_x - cx_at;
                    want_pick.shift = shift_now;
                    if (far_valid && t_y < look_center_y) {
                        want_pick.far_x = aim_x;      // 贴纸比远端还远：远端直接瞄准它
                        want_pick.far_y = t_y;
                        want_pick.injected = true;
                        if (near_valid) push_row(want_pick.near_x, want_pick.near_y);
                    } else if (near_valid && t_y < y_near) {
                        want_pick.near_x = aim_x;     // 贴纸在近端前方：近端换成贴纸点
                        want_pick.near_y = t_y;
                        want_pick.injected = true;
                        if (far_valid) push_row(want_pick.far_x, want_pick.far_y);
                    } else if (near_valid) {
                        want_pick.near_x = aim_x;     // 已经压到/越过近端：只偏置横向
                        want_pick.injected = true;
                        if (far_valid) push_row(want_pick.far_x, want_pick.far_y);
                    }
                    // 记住"这一帧真正注入过的取点目标"，环岛岔道行要用它冻结
                    if (want_pick.injected) {
                        last_injected_pick = want_pick;
                        has_last_injected = true;
                        last_injected_digit = ts.unreadable ? 0 : ts.digit;
                        last_injected_unreadable = ts.unreadable;
                    }
                }
            } else if (ring_digit_zone && has_last_injected &&
                       (ts.unreadable ? 0 : ts.digit) == last_injected_digit &&
                       ts.unreadable == last_injected_unreadable) {
                // v2.6（2026-11-29）：环岛内的岔道行 —— **冻住**上一帧的注入目标。
                // 旧做法是"本帧不注入 → PickRamp 渐出 10 帧归零 → 进环后重新注入时
                // 一步到位"，现场表现就是压过牌之后又拐一下、后轮压住内线。
                // 现在保持 injected=true 让渐出计时器不走，偏移原地不动，
                // 出岔道行后继续从冻住的位置往下走（不跳）。
                want_pick = last_injected_pick;
                want_pick.near_valid = near_valid;
                want_pick.far_valid = far_valid;
                want_pick.injected = true;
                digit_freeze_now = true;
            }
        } else if (!digit_target.state().valid || dt_params.alpha <= 0.0) {
            // 目标真的没了（或被关掉）：冻结记忆作废，别把上一张贴纸的偏移用到下一张上
            has_last_injected = false;
            // v2.15：环岛 2 的等待门控也清空 —— 下一张牌从"看见"开始重新走
            ring2_gate.reset();
        }
        // ---- 红区避让（v4.0，modules/red_avoid.hpp）----
        // **坐标口径**：检测跑在逆透视前的帧上（det_result 是原图坐标），而
        // center_route / edges.mask / lane_bounds_at 都是逆透视后的俯视图坐标。
        // 所以红区框必须先投到俯视图再交给避让器 —— 和贴纸框用的是同一张 ipm_h。
        //
        // 现场定稿方案（2026-11-29）：不再横推瞄准点，改成"自由侧单边 + 65px 走廊"重建中线：
        //   触发：红区框底行 row >= red_avoid_trigger_row（默认 210）且横向在车道内，
        //         连续 enter_frames 帧命中（红区还远时不动）；
        //   动作：红区在左用右边线、在右用左边线，中线 = 自由侧边线 ∓ corridor/2；
        //   保持：固定 single_frames 帧（24 ≈ 800ms @30fps），期间红区丢了也不回正；
        //   回正：release_frames 帧把虚宽从 corridor 渐回车道宽，再放开单边。
        // 落地方式：本帧判完把 side / corridor 交给 RoadTracker 的
        // set_single_edge + set_single_half_override，**下一帧** detect() 的逐行布线就按它走
        // （延迟 1 帧 ≈ 33ms）。优先级：红区 > 环岛单边窗口。
        trackmsg::RedReport red_report;
        {
            trackmsg::RedAvoidConfig red_cfg;
            red_cfg.enable = gcs::tuning.red_avoid_enable.load() != 0;
            // v2.14：触发判据默认走**原图**行号（现场口径"直接在原图上面控制"）
            red_cfg.trigger_raw = gcs::tuning.red_avoid_trigger_raw.load() != 0;
            red_cfg.trigger_row_raw = gcs::tuning.red_avoid_trigger_row_raw.load();
            red_cfg.trigger_row = gcs::tuning.red_avoid_trigger_row.load();
            red_cfg.enter_frames = gcs::tuning.red_avoid_enter_frames.load();
            red_cfg.corridor_px = gcs::tuning.red_avoid_corridor_px.load();
            red_cfg.single_frames = gcs::tuning.red_avoid_single_frames.load();
            red_cfg.release_frames = gcs::tuning.red_avoid_release_frames.load();
            red_cfg.enter_ramp_frames = gcs::tuning.red_avoid_enter_ramp_frames.load();
            red_cfg.rearm_frames = gcs::tuning.red_avoid_rearm_frames.load();
            red_avoider.set_config(red_cfg);
            // 本帧要躲的红区：框底行最大（离车最近）的那个，同高取面积大的。
            // 只看原图检测结果；锥桶 kCone 暂不参与（现场定：先只做红区）。
            // v2.8：red_count 统计本帧**过了面积闸门**的红区个数（上位机显示用）。
            trackmsg::RedBox red_box;
            int red_count = 0;
            // 标定四边形的下边界：着地点落到它下面就没有可信的地面坐标了。
            // （src 顺序：左上, 右上, 左下, 右下）
            int ipm_src_q[8] = {0, 0, 0, 0, 0, 0, 0, 0};
            const bool have_ipm_src = ipm_warped && gcs::ipm_copy_src(ipm_src_q);
            // 红区在俯视图里的横向跨度上限：超过它基本只能是投歪/误检（正常贴地红区
            // 也就 80~140px，车道本身才 170px 左右）。超了就退回单端，不让它打满舵。
            constexpr int kRedMaxSpanPx = 200;
            // 把着地点夹回标定区下边界。
            // 现场症状：红区贴到画面最下沿（框 6,171 116x69，底边 y=240 = 画幅底），
            // 着地点投过去 row 能到 287，被下面的 "row >= frame.rows" 整条丢掉 ——
            // 表现就是"红区就在车门口，却完全不避让"。
            auto clamp_to_calib = [&](cv::Point2f& p) {
                if (!have_ipm_src) return;
                const float x0 = static_cast<float>(ipm_src_q[4]);
                const float y0 = static_cast<float>(ipm_src_q[5]);
                const float x1 = static_cast<float>(ipm_src_q[6]);
                const float y1 = static_cast<float>(ipm_src_q[7]);
                if (std::abs(x1 - x0) < 1e-3f) return;
                const float t = std::clamp((p.x - x0) / (x1 - x0), 0.0f, 1.0f);
                const float y_bottom = y0 + t * (y1 - y0);
                if (p.y > y_bottom) p.y = y_bottom;
            };
            for (const auto& det : det_result.items) {
                if (det.cls != target::kRedZone) continue;
                ++red_count;
                // ---- 红区框 → 俯视图：上边缘、下边缘两条边都投（2026-11-26 方案 A）----
                // 为什么不能只投底边、也不能只投顶边：
                //   · 底边（近端）—— 红区贴到画面最下沿时它被画幅裁掉、又落在 IPM 标定四边形
                //     下面，直接投过去 row 能到 287（画幅只有 240），只能夹到标定线再投；
                //     夹完 row≈239、x 区间被压窄（实测 116px 源宽 → 87px 俯视宽），是**外推值**。
                //   · 顶边（远端）—— 一般正好落在标定区里面，是**真实测量**，x 区间更宽
                //     （同帧实测 −2.2~125.2），但它那一行的中线已经跑到右边去了
                //     （row≈160 处 cx≈172），单用它会算出 required=−3 → 判"够远"→ 完全不避让。
                // 所以：**行号取近端（谁先撞上谁说了算），横向取两端的并集（长矩形，按宽的算更安全）**。
                // 近端不可用时按现场约定退化到远端（"下偏差点没有了就用上偏差点"）。
                //
                // 另外：画面下边缘不是车头，实测车头到下边缘还有约 30cm 盲区地面，
                // 所以 row 压到 239 并不代表"已经压上去了"，此时仍必须继续避让
                // （这也是 row_hi 从 230 改成 239 的原因）。
                // 一条边：夹到标定线 → 投影 → 交 red_make_edge 做合理性检查
                auto project_edge = [&](float y_edge) {
                    cv::Point2f pl(static_cast<float>(det.box.x), y_edge);
                    cv::Point2f pr(static_cast<float>(det.box.x + det.box.width), y_edge);
                    clamp_to_calib(pl);
                    clamp_to_calib(pr);
                    if (ipm_warped && !ipm_h.empty()) {
                        vector<Point2f> pts{pl, pr};
                        perspectiveTransform(pts, pts, ipm_h);
                        pl = pts[0];
                        pr = pts[1];
                    }
                    return trackmsg::red_make_edge(
                        (static_cast<double>(pl.y) + pr.y) * 0.5, pl.x, pr.x,
                        frame.rows, frame.cols, kRedMaxSpanPx);
                };
                const trackmsg::RedEdge near_e =
                    project_edge(static_cast<float>(det.box.y + det.box.height));
                const trackmsg::RedEdge far_e = project_edge(static_cast<float>(det.box.y));
                if (!near_e.ok && !far_e.ok) continue;         // 两端都不可信才真的丢
                // 行号取近端、横向取并集、近端不可用退化到远端（全在 modules/red_edges.hpp）
                const trackmsg::RedSpan span = trackmsg::red_pick_span(near_e, far_e, kRedMaxSpanPx);
                if (!span.ok) continue;
                const int row = std::clamp(span.row, 0, frame.rows - 1);
                const int xl = span.x0;
                const int xr = span.x1;
                // 画框用的上边界（俯视图行号）：远端可用就用远端的行，框才有厚度
                const int y_top = std::clamp(span.y_top, 0, row);
                // area 只用于"同距离取面积大的"：用原图框面积，俯视图面积已经被拉歪了
                const int area = det.box.width * det.box.height;
                // v2.14：原图坐标的框底行（= 离车最近的那条边，触发判据）。
                // 直接用检测框，不经过 IPM：这是现场口径"直接在原图上面控制"。
                const int row_raw = det.box.y + det.box.height;
                // 谁最近谁当选：原图行号大 = 近；一样近再比俯视图行、再比面积
                if (!red_box.valid || row_raw > red_box.row_raw ||
                    (row_raw == red_box.row_raw && row > red_box.row) ||
                    (row_raw == red_box.row_raw && row == red_box.row && area > red_box.area)) {
                    red_box.valid = true;
                    red_box.x0 = xl;
                    red_box.x1 = xr;
                    red_box.y0 = static_cast<double>(y_top);
                    red_box.row = row;
                    red_box.row_raw = row_raw;
                    red_box.area = area;
                }
            }
            // 该行的中线与车道边界：中线优先走 center_route，取不到退到画幅中心。
            // 触发帧避让还没生效（下一帧 detect 才按单边走），这里取到的仍是正常中线，
            // 正好用来判"自由侧还剩多宽的缝"。
            int red_cx = frame.cols / 2;
            if (!centerline::route_x_at(center_route, red_box.row, red_cx)) {
                red_cx = center_route.empty() ? frame.cols / 2 : center_route.back().x;
            }
            // 触发几何要的是"整条车道"的左右边界：红区在路面掩码里是个洞，
            // 红区那一行直接量往往只量到洞一侧的半条车道。取红区近边以下 12 行的
            // 自由行（红区还没覆盖到那里）现算边界 —— 12 行内车道基本是直的。
            const int probe_row = std::clamp(red_box.row + 12, 0, frame.rows - 1);
            int probe_ll = 0;
            int probe_rr = 0;
            lane_bounds_at(probe_row, red_cx, probe_ll, probe_rr);
            const trackmsg::RedAvoidOutput red_out = red_avoider.step(
                red_box, red_cx, probe_ll, probe_rr, edges.lane_width_px);
            red_report.valid = red_out.valid;
            red_report.side = red_out.side;
            red_report.state = red_out.state;
            red_report.hold = red_out.hold;
            red_report.corridor = red_out.corridor;
            red_report.gap = red_out.gap;
            red_report.clamped = red_out.clamped;
            red_report.row = red_out.row;
            red_report.row_raw = red_out.row_raw;
            red_report.count = red_count;
            red_report.area = red_box.valid ? red_box.area : 0;
            red_report.enabled = red_cfg.enable ? 1 : 0;
            if (red_box.valid) {
                // 报完整的框（x, ytop, w, h），8080 上照着画出来对触发行
                red_report.box = {{static_cast<int>(std::lround(red_box.x0)),
                                   static_cast<int>(std::lround(red_box.y0)),
                                   static_cast<int>(std::lround(red_box.x1 - red_box.x0)),
                                   std::max(0, red_box.row - static_cast<int>(std::lround(red_box.y0)))}};
            }
            if (red_report.state != red_state_prev) {
                cout << "  Red avoid: "
                     << trackmsg::red_avoid_state_name(
                            static_cast<trackmsg::RedAvoidState>(red_report.state))
                     << " side=" << (red_report.side < 0 ? "L" : (red_report.side > 0 ? "R" : "-"))
                     << " corr=" << red_report.corridor << "px"
                     << " hold=" << red_report.hold << " gap=" << red_report.gap
                     << " row=" << red_report.row << " rowraw=" << red_report.row_raw
                     << " clamped=" << red_report.clamped
                     << " (prev=" << red_state_prev << ")" << endl;
                red_state_prev = red_report.state;
            }
        }
        // 统一下发**下一帧**的单边布线口径：红区避让窗口 > 环岛单边窗口。
        // 单边时半宽覆盖 = corridor/2（65px 走廊 → 33px：车中心离自由侧边线 33px）。
        // 窗口结束（IDLE）时把 single_half_override 清 0，恢复到车道宽模型。
        {
            int next_single = round_single_side;
            int next_half = 0;
            if (red_report.state != 0 && red_report.side != 0 && red_report.corridor > 0) {
                next_single = red_report.side;
                next_half = std::max(8, static_cast<int>(std::lround(
                    static_cast<double>(red_report.corridor) * 0.5)));
            }
            tracker.set_single_edge(next_single);
            tracker.set_single_half_override(next_half);
            // v2.11：把"在不在环里"也告诉循迹器 —— 环内单边半宽 60（岛沿），
            // 环外单边窗口 80（外沿）。和 set_single_edge 一样，作用于**下一帧** detect()。
            tracker.set_ring_inside(
                ring_inside_now = (round_state_now == static_cast<int>(roundabout::State::kRound1) ||
                                   round_state_now == static_cast<int>(roundabout::State::kRound2)));
        }
        // Ramp 的输入必须是"基准取点或瞄准点"，未注入时 shift 一律 0（否则残值会漏进上报）
        if (!want_pick.injected) want_pick.shift = 0;
        const trackmsg::PickRampInput applied_pick =
            pick_ramp.step(want_pick, kInjSmooth, kInjFadeFrames);
        near_center_x = static_cast<int>(std::lround(applied_pick.near_x));
        near_center_y = static_cast<int>(std::lround(applied_pick.near_y));
        look_center_x = static_cast<int>(std::lround(applied_pick.far_x));
        look_center_y = static_cast<int>(std::lround(applied_pick.far_y));
        const int digit_shift_now = applied_pick.shift;

        // ---- 岔道路径状态机（modules/fork_route.hpp，2026-12-01）----
        // 岔道地图 + 起点里程 ≥ 30000 解锁 → 尖点把赛道分左右（分界 = 本帧中线取点）→
        // 右岔道解锁左窗口 → 左折角锁定 → 消失 3 帧开始往右偏 → 航向转 50° 退出。
        // 往右偏的做法：只挪**远端取点**（+x = 右），近端保持真实车身偏差，
        // 这样"该往哪打"和"车身此刻偏多少"两项不打架（与 blind_right_turn 同思路）。
        double speed_now_fork = 0.0;
        {
            std::lock_guard<std::mutex> lock(gcs::car_mutex);
            speed_now_fork = gcs::car.speed;
        }
        fork_route::Params frp;
        frp.enable = gcs::tuning.fork_route_enable.load() != 0;
        frp.unlock_pulses = gcs::tuning.fork_route_unlock.load();
        frp.bias_px = gcs::tuning.fork_route_bias.load();
        frp.exit_delta_deg = gcs::tuning.fork_route_exit.load();
        frp.miss_frames = gcs::tuning.fork_route_miss.load();
        frp.prefer = gcs::tuning.fork_route_prefer.load();
        frp.ramp_frames = gcs::tuning.fork_route_ramp.load();
        fork_route_sm.set_params(frp);
        fork_route::Input fri;
        fri.fork_map = (roundabout_sm.snapshot().map == roundabout::MapKind::kFork);
        fri.mileage_pulses = start_pulses_now;
        fri.speed = speed_now_fork;
        fri.tip_valid = edges.right_tip_corner.valid != 0;
        fri.tip_x = static_cast<double>(edges.right_tip_corner.x);
        fri.center_valid = far_valid || near_valid;
        fri.center_x = static_cast<double>(far_valid ? look_center_x : near_center_x);
        fri.left_corner_valid = edges.left_block_corner.valid != 0;
        fri.yaw_deg = yaw_now_deg;
        const bool fork_injecting = fork_route_sm.update(fri);
        const fork_route::Output& fr_out = fork_route_sm.snapshot();
        edges.route_stage = static_cast<int>(fr_out.stage);
        edges.route_kind = static_cast<int>(fr_out.route);
        edges.route_tip_unlocked = fr_out.tip_unlocked ? 1 : 0;
        edges.route_left_unlocked = fr_out.left_unlocked ? 1 : 0;
        edges.route_left_latched = fr_out.left_latched ? 1 : 0;
        edges.route_left_miss = fr_out.left_miss;
        edges.route_bias_px = fr_out.bias_px;
        edges.route_yaw0 = fr_out.yaw0_deg;
        edges.route_yaw_delta = fr_out.yaw_delta_deg;
        if (fork_injecting && fr_out.bias_px > 0.5) {
            const int fork_shift = static_cast<int>(std::lround(fr_out.bias_px));
            look_center_x = std::clamp(look_center_x + fork_shift, 0, frame.cols - 1);
            far_valid = true;
        }

        // ---- 盲右弯兜底（modules/blind_right_turn.hpp，2026-12-01）----
        // T 字右拐视觉丢线：门控（岔道+里程+航向 85~110°）→ 触发（左右都丢+上边界近）
        // → far 点替换为固定右偏点（frame.cols/2 + offset_px, feedforward_y）
        // → 转过 75° 交回正常。控制律零改动，near 仍用真实近端。
        int blind_top_row = -1;
        if (!edges.mask.empty() && edges.mask.cols == frame.cols) {
            // mask 上边界 = 最上方那一行白像素占比 > 30% 的行
            static Mat row_sum_blind;
            reduce(edges.mask, row_sum_blind, 1, REDUCE_SUM, CV_32S);
            const int* rs = row_sum_blind.ptr<int>();
            const int need = std::max(1, static_cast<int>(frame.cols * 0.3));
            for (int r = 0; r < edges.mask.rows; ++r) {
                if (rs[r] / 255 >= need) { blind_top_row = r; break; }
            }
        }
        blindright::Params bp;
        // 岔道路径状态机在注入期间优先：它的触发更早（左折角消失），退出角也更小（50°）。
        // 两者门控重叠（都是岔道+30000），同时生效会互相拉扯，所以注入时压住 blind。
        bp.enable = gcs::tuning.blind_enable.load() != 0 && !fork_injecting;
        bp.unlock_pulses = gcs::tuning.blind_unlock_pulses.load();
        bp.yaw_enter_min = gcs::tuning.blind_yaw_enter_min.load();
        bp.yaw_enter_max = gcs::tuning.blind_yaw_enter_max.load();
        bp.enter_confirm = gcs::tuning.blind_enter_confirm.load();
        bp.lost_frames = gcs::tuning.blind_lost_frames.load();
        bp.offset_px = gcs::tuning.blind_offset_px.load();
        bp.top_dist_max = gcs::tuning.blind_top_dist_max.load();
        bp.exit_delta_deg = gcs::tuning.blind_exit_delta.load();
        blindright::Input bi;
        bi.map_kind = static_cast<int>(roundabout_sm.snapshot().map);
        bi.mileage_pulses = start_pulses_now;
        bi.yaw_deg = yaw_now_deg;
        bi.left_used = edges.used_left != 0;
        bi.right_used = edges.used_right != 0;
        bi.top_row = blind_top_row;
        bi.feedforward_y = y_look;
        bi.frame_cols = frame.cols;
        const bool blind_overridden = blind_right.update(bi, bp);
        if (blind_overridden) {
            look_center_x = blind_right.state().far_x;
            look_center_y = blind_right.state().far_y;
            far_valid = true;
        }

        // 角度律：总偏差 = far_gain×远端方位角 + near_gain×近端方位角（度，锚点=画幅底边中点）
        // 远端无效时 compute_steer_angle 自己退化成只算近端项，不会因为远端断了一片空白
        trackmsg::AngleSteerInputs steer_in;
        steer_in.near_valid = near_valid;
        steer_in.near_x = near_center_x;
        steer_in.near_y = near_center_y;
        steer_in.far_valid = far_valid;
        steer_in.far_x = look_center_x;
        steer_in.far_y = look_center_y;
        steer_in.anchor_x = frame.cols / 2;
        steer_in.anchor_y = frame.rows - 1;

        trackmsg::AngleSteerParams steer_params;
        steer_params.far_gain = gcs::tuning.far_gain.load();
        steer_params.near_gain = gcs::tuning.near_gain.load();

        const double steer_command =
            trackmsg::compute_steer_angle(steer_in, steer_params, &steer_terms);
        const int near_offset_px = near_valid ? near_center_x - frame.cols / 2 : 0;
        const int far_offset_px = far_valid ? look_center_x - frame.cols / 2 : 0;
        // 8081 叠加 / 日志 / 快照三家共用同一份取点，避免各自再拼一遍 (valid,x,y,offset)
        PickPoint near_pick;
        near_pick.valid = near_valid;
        near_pick.x = near_center_x;
        near_pick.y = near_center_y;
        near_pick.offset_px = near_offset_px;
        PickPoint far_pick;
        far_pick.valid = far_valid;
        far_pick.x = look_center_x;
        far_pick.y = look_center_y;
        far_pick.offset_px = far_offset_px;
#ifdef TRACK_ROBOT_WITH_ROS
        std_msgs::msg::Float32MultiArray steer_message;
        steer_message.data = {
            near_valid ? 1.0F : 0.0F,
            static_cast<float>(steer_command)};
        steer_publisher->publish(steer_message);
#endif

        // 停车条件分两条命令（m05355）：
        //   ① 黄线停车：稳定识别后黄线稳定消失 → 0x02；串口桥连发 5 帧（每 30ms 一帧），
        //      **不等 0x12 回执**，发完立刻恢复偏差帧；
        //   ② 最终停车：赛道到头（全宽上边缘到底 / 整片黑触发）→ 0x03，
        //      下位机不回复，桥锁死持续发送，偏差帧永久压住，直到重启。
        if (request_stop) {
#ifdef TRACK_ROBOT_WITH_ROS
            std_msgs::msg::UInt8 stop_message;
            stop_message.data = track_robot::kCmdStop;
            action_publisher->publish(stop_message);
#endif
        }
        if (end_stop.stopped()) {
#ifdef TRACK_ROBOT_WITH_ROS
            std_msgs::msg::UInt8 final_stop_message;
            final_stop_message.data = track_robot::kCmdFinalStop;
            action_publisher->publish(final_stop_message);
#endif
        }

        // ---- 8081 二值预览：只有"真的有人在看"才画，且只发 15fps ----
        // 绘制 + mask 全画幅拷贝 + findContours 合起来 2~4 ms/帧。
        // 上位机没开预览时这些活全是白干——CPU 掉不下来的大头就在这里（之前每帧无条件画）。
        // 掩码是给人看轮廓的，15fps 足够，编码线程能少一半活。
        const bool want_binary_preview =
            binary_streamer.hasClient() && (frameCount & 1) == 0;
        if (want_binary_preview) {
            const auto draw_started = SteadyClock::now();
            binary_preview.setTo(0);
            // 掩码只有本帧 ROI 之后的行数（未 IPM 时会抬到 raw_crop_top），起点得按 mask 高度反推
            const Mat& mask = edges.mask;
            if (mask.rows > 0 && mask.rows <= frame.rows && mask.cols == frame.cols) {
                const int mask_top = frame.rows - mask.rows;
                mask.copyTo(binary_preview(Rect(0, mask_top, mask.cols, mask.rows)));
            }
            // 黄边沿（轮廓）只为画图而建，不进中线计算
            tracker.build_display_boundaries(edges.mask, roi_top_effective, road_params,
                                             edges.road_boundaries);
            overlay::BinaryOverlayInput ov_in;
            ov_in.edges = &edges;
            ov_in.detected = detected;
            ov_in.near = near_pick;
            ov_in.far = far_pick;
            ov_in.stop_target_row = gcs::tuning.stop_top_row.load();
            // 8081 顶部两行中文：路口判定（岔道/圆环）+ 环岛阶段（环岛1/环岛2）。
            // 原来的 cmd/far/near、ft/nt 数字 HUD 撤掉了：这些数每帧日志和 /state 都有，
            // 屏幕上换成"车自己怎么认这条路"，现场看画面就能对上判定。
            ov_in.round_out = roundabout_sm.snapshot();
            // 2026-12-01：转弯类型（直角/大弯道/未定）画在「停车：XXX」同一行右侧
            ov_in.turn = &turn_classer.state();
            // 盲右弯诊断（2026-12-01）：实时编码器里程 + 偏航 + 触发状态，画在转弯状态字右边
            ov_in.mileage_pulses = start_pulses_now;
            ov_in.yaw_deg = yaw_now_deg;
            ov_in.blind_stage = static_cast<int>(blind_right.state().stage);
            const auto drawn_boundaries =
                overlay::draw_binary_overlay(binary_preview, binary_overlay, ov_in);
            (void)drawn_boundaries;   // 段数/点数仅保留在返回值里，供需要时接日志
            timing.draw = ms_since(draw_started);
        }

        if (frameCount % 10 == 0) {
            // 日志里的"Road segs / Boundary segments"需要轮廓段数：没画 8081 时补算这一次。
            // 3 次/秒 vs 原来 30 次/秒，日志内容一点没少。
            if (edges.road_boundaries.empty() && !edges.mask.empty()) {
                tracker.build_display_boundaries(edges.mask, roi_top_effective, road_params,
                                                 edges.road_boundaries);
            }
            overlay::FrameLogInput log_in;
            log_in.frame_count = frameCount;
            log_in.detected = detected;
            log_in.edges = &edges;
            log_in.near = near_pick;
            log_in.far = far_pick;
            log_in.near_row = gcs::tuning.near_offset_y.load();
            log_in.measured_yellow = &measured_yellow_line;
            log_in.steer = &steer_terms;
            overlay::log_frame_status(log_in);
        }

        // ---- 帧率 + 每帧快照（上位机 /state 用） ----
        ++fps_frames;
        {
            const auto now = std::chrono::steady_clock::now();
            const double elapsed = std::chrono::duration<double>(now - fps_started).count();
            if (elapsed >= 1.0) {
                last_fps = fps_frames / elapsed;
                fps_frames = 0;
                fps_started = now;
            }
        }
        // ---- 数字识别：把这一帧投给 worker ----
        // 为什么必须在俯视图上做：逆透视前贴纸只有 ~12px 高（低机位斜看地面被压得很扁），
        // 椭圆拟合会因为贴边/太扁而失败；投到俯视图后贴纸约 30x30，矫正才有意义。
        // 每 3 帧投一次（10Hz）足够：贴纸是静止目标。worker 正忙就丢掉这一帧，不排队。
        //
        // digit_scan.stamp_ms 是**输入帧的采集时刻**，不是 worker 算完的时刻。
        // 决策层据此判观测年龄：过期的不采信，因为俯视图是相机系、车在动，
        // 旧坐标会指向贴纸身后，还会让"换远端点还是近端点"的分支选错。
        const bool digit_submit_now = digit_scan_ready && (frameCount % 3) == 0;
        if (digit_submit_now) {
            digit_worker.submit(frame, det_result.items, ipm_h, frameCount, frame_stamp_ms);
        }

        const auto enc_started = SteadyClock::now();
        // 8080：逆透视彩色画面 + 最终停车的上边缘红线（武装后才有）
        // 黄框**不**在这里画（2026-11-29）：黄线检测跑在**原图**上，框搬到 8083 原图视图直画。
        // 投到俯视图会被近端放大（实测 6.8 倍）且依赖标定，现场根本看不出"框到底套没套住黄带"。
        // 没人看 8080 时连 clone + 画线都省掉（每帧一次全画幅 clone）
        const bool draw_stop_line =
            edges.stop_locked && edges.stop_line_x0 >= 0 && edges.stop_line_y >= 0;
        if (streamer.hasClient() || raw_draw_now) {
            Mat colour_debug = frame;
            const bool draw_det = !det_result.items.empty() || !digit_scan.items.empty() ||
                digit_target.state().digit != 0 || digit_target.state().unreadable ||
                red_report.state != 0;
            if (draw_stop_line || draw_det || raw_draw_now) {
                colour_debug = frame.clone();
                if (draw_stop_line) {
                    const int sx0 = std::clamp(edges.stop_line_x0, 0, colour_debug.cols - 1);
                    const int sx1 = std::clamp(edges.stop_line_x1, 0, colour_debug.cols - 1);
                    const int sy = std::clamp(edges.stop_line_y, 0, colour_debug.rows - 1);
                    line(colour_debug, Point(sx0, sy), Point(sx1, sy), Scalar(0, 0, 255), 2, LINE_8);
                }
            }
            // 检测目标：俯视图上**只画中心十字 + 类别字母**，不画矩形。
            // 逆透视会把贴近镜头下沿的框放大到半屏（实测 6.81 倍），画矩形会把画面糊住，
            // 看着像"整条赛道被框住"，反而让人以为检测错了。要看框准不准请用 8083 原图。
            for (const target::Det& d : det_result.items) {
                // 贴纸不在这里画：只有"蓝圆矫正成功"的才算真贴纸（滤掉蓝地垫的误报），
                // 它们的框由下面的 digit_scan.items 统一画。
                if (d.cls == target::kSticker && digit_ok) continue;
                vector<Point2f> corners{ {float(d.box.x), float(d.box.y)},
                    {float(d.box.x + d.box.width), float(d.box.y)},
                    {float(d.box.x + d.box.width), float(d.box.y + d.box.height)},
                    {float(d.box.x), float(d.box.y + d.box.height)} };
                if (ipm_warped && !ipm_h.empty()) perspectiveTransform(corners, corners, ipm_h);
                const Rect bound =
                    boundingRect(corners) & Rect(0, 0, colour_debug.cols, colour_debug.rows);
                if (bound.width <= 0 || bound.height <= 0) continue;
                const Scalar col = (d.cls == target::kSticker) ? Scalar(0, 255, 0)
                                  : (d.cls == target::kCone)  ? Scalar(0, 0, 255)
                                                              : Scalar(0, 160, 255);
                const Point c(bound.x + bound.width / 2, bound.y + bound.height / 2);
                drawMarker(colour_debug, c, col, MARKER_CROSS, 12, 1);
                const char* tag = (d.cls == target::kSticker)
                    ? "S"
                    : (d.cls == target::kCone ? "C" : "R");
                putText(colour_debug, tag, Point(c.x + 7, std::max(10, c.y - 7)),
                        FONT_HERSHEY_SIMPLEX, 0.4, col, 1, LINE_AA);
            }
            // 数字识别结果：框 + 数字（判定完成的加 !）
            for (const auto& dg : digit_scan.items) {
                if (dg.box.width <= 0 || dg.box.height <= 0) continue;
                const Scalar col = dg.decided ? Scalar(0, 255, 0) : Scalar(0, 200, 255);
                rectangle(colour_debug, dg.box, col, 1);
                const string txt = to_string(dg.digit) + (dg.decided ? "!" : "");
                // 框贴着画面下沿时，字画在下面会被裁掉 —— 改成画在框内上沿
                const int ty = (dg.box.y + dg.box.height + 11 < colour_debug.rows - 2)
                    ? dg.box.y + dg.box.height + 11
                    : std::min(colour_debug.rows - 2, dg.box.y + 11);
                putText(colour_debug, txt, Point(dg.box.x, ty),
                        FONT_HERSHEY_SIMPLEX, 0.5, col, 1, LINE_AA);
            }
            // 左上角中文路口状态：第一行 岔道/圆环，第二行 环岛1/环岛2，第三行固定显示
            // 当前实际在用的边（左单边/右单边/双边）。和 8081 共用同一套位图字模。
            const roundabout::Output& map_out = roundabout_sm.snapshot();
            const int track_mode = (edges.used_left && !edges.used_right) ? -1
                                 : ((edges.used_right && !edges.used_left) ? 1 : 0);
            const int map_hud_lines =
                overlay::draw_map_status(colour_debug, map_out, track_mode, 2);
            const int hud_y0 = 14 + map_hud_lines * 17;
            // 决策目标：十字标在目标贴纸上，并显示"往哪个数字压、有没有被边沿挡住"
            {
                const auto& ts = digit_target.state();
                if (ts.digit != 0 || ts.unreadable) {
                    const Scalar tcol = ts.clamped ? Scalar(0, 0, 255) : Scalar(0, 255, 0);
                    drawMarker(colour_debug, Point(ts.x, ts.y), tcol, MARKER_CROSS, 14, 1);
                    // putText 没有中文字形（会变成 "?"），HUD 一律用英文
                    // 读不出的牌数字未知，用 "?" 表示（v3.2 恢复）
                    const string tgt_num = ts.unreadable ? string("?") : to_string(ts.digit);
                    const string tag = "TGT " + tgt_num + (ts.holding ? " hold" : "") +
                        (ts.committed ? " LOCK" : "") +
                        (digit_ring_wait_now ? " wait" : "") +
                        (ts.clamped ? " clamp" : "") + (digit_freeze_now ? " ring" : "") +
                        " shift=" + to_string(digit_shift_now);
                    putText(colour_debug, tag, Point(4, hud_y0), FONT_HERSHEY_SIMPLEX, 0.4, tcol, 1,
                            LINE_AA);
                }
            }
            // 红区避让（v4.0）：只要俯视图里有红区就画 —— 红区框 + 触发行虚线（调触发行对齐用），
            // 避让窗口内再画避让后的近端点十字和 HUD 文字（状态/自由侧/走廊宽/剩余帧）。
            // 红区还远（框底行 < 触发行）时 HUD 显示 "RED wait row=NN"，能直接看出"什么时候会触发"。
            // 注意：putText 的 Hershey 字体没有中文字形，写中文会全变成 "?"，这里只用英文。
            const bool red_box_on = red_report.box[2] > 0 && red_report.box[3] > 0;
            if (red_report.state != 0 || red_box_on) {
                // 红区框（俯视图投影）：框底行 >= 触发行才动作，调触发行就看框底和这条虚线
                if (red_box_on) {
                    const Rect rbox(red_report.box[0], red_report.box[1],
                                    red_report.box[2], red_report.box[3]);
                    const Rect clipped = rbox & Rect(0, 0, colour_debug.cols, colour_debug.rows);
                    if (clipped.width > 0 && clipped.height > 0) {
                        rectangle(colour_debug, clipped, Scalar(255, 0, 255), 1, LINE_AA);
                    }
                }
                // v2.14：触发行和"实际比的那一行"要同一个口径 —— 原图触发就在原图上画虚线
                const int trigger_row_now = gcs::tuning.red_avoid_trigger_raw.load() != 0
                                                ? gcs::tuning.red_avoid_trigger_row_raw.load()
                                                : gcs::tuning.red_avoid_trigger_row.load();
                const int row_now = (gcs::tuning.red_avoid_trigger_raw.load() != 0)
                                        ? red_report.row_raw
                                        : red_report.row;
                if (trigger_row_now > 0 && trigger_row_now < colour_debug.rows) {
                    for (int x = 0; x < colour_debug.cols; x += 10) {
                        line(colour_debug, Point(x, trigger_row_now),
                             Point(std::min(colour_debug.cols - 1, x + 5), trigger_row_now),
                             Scalar(200, 0, 200), 1, LINE_8);
                    }
                }
                const Scalar rcol = red_report.clamped ? Scalar(0, 0, 255) : Scalar(255, 0, 255);
                string rtag;
                if (red_report.state == 0) {
                    // 红区在画面里但还没压到触发行：只提示，不动方向（触发行=0 时提示已关闭）
                    rtag = (trigger_row_now > 0)
                        ? ("RED wait row=" + to_string(row_now) + " (need>=" +
                           to_string(trigger_row_now) + ")")
                        : ("RED row=" + to_string(row_now) + " (trigger off)");
                } else {
                    if (near_pick.valid) {
                        drawMarker(colour_debug,
                                   Point(std::clamp(near_pick.x, 0, colour_debug.cols - 1),
                                         std::clamp(near_pick.y, 0, colour_debug.rows - 1)),
                                   rcol, MARKER_TILTED_CROSS, 12, 1);
                    }
                    rtag = string("RED ") +
                        (red_report.state == 1 ? "SINGLE" : "RELEASE") +
                        (red_report.side < 0 ? " L" : (red_report.side > 0 ? " R" : "")) +
                        " corr=" + to_string(red_report.corridor) + "px" +
                        (red_report.clamped ? " narrow" : "") +
                        ((red_report.state == 1) ? (" hold=" + to_string(red_report.hold)) : "");
                }
                putText(colour_debug, rtag, Point(4, hud_y0 + 14), FONT_HERSHEY_SIMPLEX, 0.4, rcol, 1,
                        LINE_AA);
            }
            // 左上角小字：本帧检测到几个目标 + 检测耗时（确认检测在工作）
            if (!det_result.items.empty()) {
                const string head = "HSV " + to_string(det_result.items.size()) + " (" +
                                    to_string(det_result.ms) + "ms)";
                putText(colour_debug, head, Point(4, colour_debug.rows - 6),
                        FONT_HERSHEY_SIMPLEX, 0.35, Scalar(0, 255, 0), 1, LINE_AA);
            }
            // 8083 要带绘制的画面：直接把这份画好的图留一份（浅拷贝，共用同一块缓冲）。
            // 安全前提：raw_draw_now 已进上面的 clone 条件，colour_debug 一定是独立 clone；
            // 后面只读不写，下一帧 frame 重新绑定，不会改到这块内存。
            if (raw_draw_now && ipm_warped) {
                ipm_draw_view = colour_debug;
            }
            if (streamer.hasClient()) {
                streamer.updateFrame(colour_debug);
            }
        }
        if (want_binary_preview) binary_streamer.updateFrame(binary_overlay);
        // ---- 8083「原图 + 检测框」：原图坐标直接画，零投影、零畸变 ----
        // 检测本来就是在逆透视前的 320x240 上算的，和 raw_view 完全同坐标系，
        // 所以这里一个透视变换都不用做：框的位置和大小就是它在真实画面里的样子。
        // 只在"这一帧真要推 8083 且 raw_stream_draw=1 且 raw_stream_ipm=0"时才 clone+画，
        // 没人看流就零开销。
        const bool want_raw_overlay =
            raw_draw_now && gcs::tuning.raw_stream_ipm.load() == 0 && !raw_view.empty();
        if (want_raw_overlay) {
            raw_draw_view = raw_view.clone();
            // ---- 黄线框：原图坐标直画（检测本来就在这张图上算，零投影、零畸变）----
            // 8080 不再画投影框了：黄线检测在原图，框搬到 8083 原图视图。
            // 同时把两个"看得见"的调参参照画上：yellow_near_y 阈值虚线 + 状态机 HUD。
            {
                const int near_line_y = std::clamp(gcs::tuning.yellow_near_y.load(),
                                                   0, raw_draw_view.rows - 1);
                // "只认近端(原图底边y≥)" 参数 -> 画面上一条虚线，调参一一对应
                for (int x = 0; x < raw_draw_view.cols; x += 10) {
                    line(raw_draw_view, Point(x, near_line_y),
                         Point(std::min(raw_draw_view.cols - 1, x + 5), near_line_y),
                         Scalar(0, 200, 200), 1, LINE_8);
                }
                // "触发行"参数 -> 一条红色实线：武装后黄框底边到这条线就直接停车。
                // stop_y=0 视为关闭触发行，不画线（只靠完全丢失兜底）。
                // 不在线上写数字：底部 HUD 的 t 字段就是它（t225），写字会和 YEL HUD 打架。
                const int stop_row_set = gcs::tuning.yellow_stop_y.load();
                if (stop_row_set > 0) {
                    const int stop_row_y = std::clamp(stop_row_set, 0, raw_draw_view.rows - 1);
                    line(raw_draw_view, Point(0, stop_row_y),
                         Point(raw_draw_view.cols - 1, stop_row_y), Scalar(0, 0, 255), 1, LINE_8);
                }
                if (measured_yellow_line.valid) {
                    const Rect box = measured_yellow_line.box &
                                     Rect(0, 0, raw_draw_view.cols, raw_draw_view.rows);
                    if (box.width > 0 && box.height > 0) {
                        rectangle(raw_draw_view, box, Scalar(0, 255, 255), 1);
                        putText(raw_draw_view, "Y" + to_string(measured_yellow_line.area),
                                Point(std::max(0, box.x), std::max(9, box.y - 3)),
                                FONT_HERSHEY_SIMPLEX, 0.34, Scalar(0, 255, 255), 1, LINE_AA);
                    }
                }
                // 状态机实时量（在底部 HUD 上一行），和面板黄线参数一一对应：
                //   c置信/当前档阈值、b=框底边(原图行)、n=是否进近端、t=触发行(0=关)、
                //   L=丢失/阈值、ev=已触发停车次数、r=上次触发原因(0无/1触发行/2丢失)、
                //   cd=冷却剩余帧；前两档切换由 early_count 决定
                char ybuf[96];
                std::snprintf(ybuf, sizeof(ybuf),
                              "YEL %s c%.2f/%.2f b%d n%d t%d L%d/%d ev%d r%d cd%d",
                              measured_yellow_line.valid ? "ok" : "--",
                              stop_detector.confidence(), stop_detector.conf_target(),
                              measured_yellow_line.valid
                                  ? measured_yellow_line.box.y + measured_yellow_line.box.height
                                  : 0,
                              stop_detector.in_near_zone(measured_yellow_line) ? 1 : 0,
                              gcs::tuning.yellow_stop_y.load(),
                              stop_detector.lost_streak(), stop_detector.lost_target(),
                              stop_detector.event_count(), stop_detector.last_trigger_reason(),
                              stop_detector.cooldown_left());
                putText(raw_draw_view, ybuf, Point(4, raw_draw_view.rows - 20),
                        FONT_HERSHEY_SIMPLEX, 0.34, Scalar(0, 255, 255), 1, LINE_AA);
            }
            // 数字流水线可用时，贴纸由下面的"数字框"代表（和 8080 一致）；
            // 不可用时才退回画检测框，免得同一张贴纸画两个框。
            const bool raw_have_digit_box = digit_ok && !digit_scan.items.empty();
            for (const target::Det& d : det_result.items) {
                if (d.cls == target::kSticker) {
                    if (raw_have_digit_box) continue;   // 交给下面的数字框
                    rectangle(raw_draw_view, d.box, Scalar(255, 255, 0), 1);
                    putText(raw_draw_view, "S", Point(d.box.x, std::max(10, d.box.y - 3)),
                            FONT_HERSHEY_SIMPLEX, 0.36, Scalar(255, 255, 0), 1, LINE_AA);
                    continue;
                }
                const Scalar col = (d.cls == target::kCone) ? Scalar(0, 0, 255) : Scalar(0, 160, 255);
                rectangle(raw_draw_view, d.box, col, 1);
                const char* tag = (d.cls == target::kCone) ? "C" : "R";
                const string txt = string(tag) + " " + to_string(d.box.width) + "x" +
                                   to_string(d.box.height);
                putText(raw_draw_view, txt, Point(d.box.x, std::max(10, d.box.y - 3)),
                        FONT_HERSHEY_SIMPLEX, 0.38, col, 1, LINE_AA);
            }
            // ---- 数字框：画在**原图**上（2026-11-26）----
            // DigitOut.box 是俯视图坐标，直接画到原图上位置是错的，所以把 4 个角用
            // ipm_h 的逆变换投回原图，画成**四边形**（逆透视会把它转一个角度，
            // 用轴对齐矩形包起来会明显偏大、看着像框错了）。
            // 绿 = 已定型，橙 = 还在投票。文字 "6! 96%" / "? 68%"。
            int raw_digit_ok = 0;
            if (raw_have_digit_box && !ipm_h.empty()) {
                cv::Mat h_inv;
                if (cv::invert(ipm_h, h_inv)) {
                    for (const auto& dg : digit_scan.items) {
                        if (dg.box.width <= 0 || dg.box.height <= 0) continue;
                        vector<Point2f> quad{
                            {static_cast<float>(dg.box.x), static_cast<float>(dg.box.y)},
                            {static_cast<float>(dg.box.x + dg.box.width),
                             static_cast<float>(dg.box.y)},
                            {static_cast<float>(dg.box.x + dg.box.width),
                             static_cast<float>(dg.box.y + dg.box.height)},
                            {static_cast<float>(dg.box.x),
                             static_cast<float>(dg.box.y + dg.box.height)}};
                        perspectiveTransform(quad, quad, h_inv);
                        bool bad = false;
                        vector<Point> poly;
                        poly.reserve(4);
                        for (const auto& p : quad) {
                            if (!std::isfinite(p.x) || !std::isfinite(p.y)) { bad = true; break; }
                            poly.emplace_back(static_cast<int>(std::lround(p.x)),
                                              static_cast<int>(std::lround(p.y)));
                        }
                        if (bad) continue;
                        // 整个四边形都跑到画面外才丢；贴边时角飞出去照样画（会自己裁）
                        const Rect b = boundingRect(poly);
                        if (b.x + b.width < 0 || b.y + b.height < 0 || b.x > raw_draw_view.cols ||
                            b.y > raw_draw_view.rows) {
                            continue;
                        }
                        const Scalar dcol = dg.decided ? Scalar(0, 255, 0) : Scalar(0, 200, 255);
                        vector<vector<Point>> outline{poly};
                        polylines(raw_draw_view, outline, true, dcol, 1, LINE_AA);
                        char buf[40];
                        if (dg.decided && dg.digit > 0) {
                            std::snprintf(buf, sizeof(buf), "%d! %.0f%%", dg.digit,
                                          static_cast<double>(dg.prob) * 100.0);
                        } else if (dg.digit > 0) {
                            std::snprintf(buf, sizeof(buf), "%d? %.0f%%", dg.digit,
                                          static_cast<double>(dg.prob) * 100.0);
                        } else {
                            std::snprintf(buf, sizeof(buf), "? %.0f%%",
                                          static_cast<double>(dg.prob) * 100.0);
                        }
                        // 文字画在四边形上边那条边上方，贴到画幅顶就压到边内
                        const int ty = std::clamp(b.y - 3, 10, raw_draw_view.rows - 2);
                        const int tx = std::clamp(b.x, 0, std::max(0, raw_draw_view.cols - 40));
                        putText(raw_draw_view, buf, Point(tx, ty), FONT_HERSHEY_SIMPLEX, 0.38, dcol,
                                1, LINE_AA);
                        if (dg.decided) ++raw_digit_ok;
                    }
                }
            }
            {   // 底部 HUD：检测数 + 耗时 + 数字决策（有贴纸时带上"认到几 / 让多少"）
                string head = "HSV " + to_string(det_result.items.size()) + " (" +
                              to_string(det_result.ms) + "ms)";
                if (digit_ok) {
                    if (raw_digit_ok == 0) {
                        head += " | no digit";
                    } else {
                        head += " | D" + to_string(raw_digit_ok);
                    }
                    const auto ts = digit_target.state();
                    if (ts.digit > 0) {
                        head += " sel" + to_string(ts.digit) + " sh" +
                                (digit_shift_now >= 0 ? "+" : "") + to_string(digit_shift_now);
                    }
                }
                putText(raw_draw_view, head, Point(4, raw_draw_view.rows - 6),
                        FONT_HERSHEY_SIMPLEX, 0.34, Scalar(0, 255, 0), 1, LINE_AA);
            }
        }
        // raw_push_now 在决定要不要留 raw_view 时已经算过，这里必须用同一个判据，
        // 否则会在"这帧没留原图"时把一个空 Mat 推给 8083。
        // 按 raw_stream_ipm 分两条完全独立的路：
        //   1 → 俯视图（带绘制优先，其次干净）；0 → 相机原图（带框优先，其次干净）
        if (raw_push_now) {
            if (gcs::tuning.raw_stream_ipm.load() != 0) {
                if (!ipm_draw_view.empty()) {
                    raw_streamer.updateFrame(ipm_draw_view);
                } else if (!ipm_view.empty()) {
                    raw_streamer.updateFrame(ipm_view);
                } else if (!raw_view.empty()) {
                    raw_streamer.updateFrame(raw_view);
                }
            } else {
                if (!raw_draw_view.empty()) {
                    raw_streamer.updateFrame(raw_draw_view);
                } else if (!raw_view.empty()) {
                    raw_streamer.updateFrame(raw_view);
                }
            }
        }
        timing.enc = ms_since(enc_started);

        // 检测/识别节流日志：没人看 8080 时也能从 journalctl 确认整条链在工作
        if ((frameCount % 60) == 0) {
            cout << "hsv: n=" << det_result.items.size() << " ms=" << det_result.ms
                 // v2.11：本帧单边吃到的半宽（60=环内岛沿 / 80=出环窗口 / -1=走车道宽/2）
                 << " half=" << tracker.last_single_half()
                 << " ring=" << (ring_inside_now ? 1 : 0);
            for (const target::Det& d : det_result.items) {
                cout << " [" << target::kind_name(d.cls) << " " << static_cast<int>(d.box.x) << ","
                     << static_cast<int>(d.box.y) << " " << d.box.width << "x" << d.box.height
                     << "]";
            }
            cout << endl;
            if (!digit_scan.items.empty()) {
                cout << "digit:";
                for (const auto& dg : digit_scan.items) {
                    cout << " " << dg.digit << "(" << static_cast<int>(dg.prob * 100.f) << "%"
                         << (dg.decided ? "定" : "") << ")@" << dg.box.x << "," << dg.box.y;
                }
                cout << endl;
            }
            // 红区避让：只在真的在躲/回正时打，避免刷屏
            if (red_report.state != 0) {
                cout << "red: state="
                     << trackmsg::red_avoid_state_name(
                            static_cast<trackmsg::RedAvoidState>(red_report.state))
                     << " side=" << (red_report.side < 0 ? "L" : (red_report.side > 0 ? "R" : "-"))
                     << " corr=" << red_report.corridor << "px"
                     << " hold=" << red_report.hold << " gap=" << red_report.gap
                     << " clamped=" << red_report.clamped
                     << " row=" << red_report.row
                     << " rowraw=" << red_report.row_raw
                     // n = 过面积闸门的红区个数，area = 选中那个的框面积
                     << " n=" << red_report.count << " area=" << red_report.area << endl;
            }
            // 决策结果：跟的是哪个数字、平移了多少、有没有被边沿挡住
            {
                const auto& ts = digit_target.state();
                // 读不出的牌：d 打 -1（和"没有目标 d=0"区分开），state 打"读不出"
                cout << "tgt: d=" << (ts.unreadable ? -1 : ts.digit)
                     << " state=" << (ts.unreadable ? "读不出"
                                        : (ts.digit == 0 ? "无" : (ts.holding ? "保持" : "跟随")))
                     << " shift=" << digit_shift_now << "px"
                     << " alpha=" << std::setprecision(2) << dt_params.alpha
                     << " clamp=" << (ts.clamped ? 1 : 0)
                     // v2.6：ring=1 表示这一帧在环岛内被"冻结"（岔道行，偏移原地不动）
                     //      ease 表示环岛内已打开"重新注入渐入"（不再一帧跳到位）
                     << " ring=" << (digit_freeze_now ? 1 : 0)
                     << " ease=" << (pick_ramp.ease_resume() ? 1 : 0)
                     // v2.8：lock=1 表示已定案（之后不会改判），cd=定案时锁的数字，cy=锁定时行号
                     << " lock=" << (ts.committed ? 1 : 0)
                     << " cd=" << ts.commit_digit
                     << " cy=" << ts.commit_y
                     // v2.9：ringwait=1 表示环岛内"已定案但还没到控制行"，本帧故意不注入
                     << " ringwait=" << (digit_ring_wait_now ? 1 : 0)
                     // v2.12：r2wait=1 = 环岛 2 正在等牌完全消失（这帧故意不压）
                     << " r2wait=" << (digit_ring2_wait_now ? 1 : 0)
                     // v2.13：r2d = 距最后一次真正看到这张牌过了多少 ms（等够 delay 才动手）
                     << " r2d=" << digit_ring2_age_now
                     << " hold=" << (ts.holding ? 1 : 0)
                     << " rstate=" << round_state_now
                     << " @ " << ts.x << "," << ts.y << std::setprecision(6) << endl;
            }
        }

        // 数字识别 + 决策结果上报（上位机画表用）
        DigitReport digit_report;
        digit_report.items.reserve(digit_scan.items.size());
        for (const auto& dg : digit_scan.items) {
            digit_report.items.push_back({dg.digit,
                                          static_cast<int>(std::lround(dg.prob * 100.f)),
                                          dg.decided ? 1 : 0,
                                          static_cast<int>(std::lround(dg.aim.x)),
                                          static_cast<int>(std::lround(dg.aim.y))});
        }
        {
            const auto& ts = digit_target.state();
            digit_report.target_digit = ts.digit;
            digit_report.target_x = ts.x;
            digit_report.target_y = ts.y;
            digit_report.target_state = (ts.digit == 0) ? 0 : (ts.holding ? 2 : 1);
            digit_report.clamped = ts.clamped ? 1 : 0;
            digit_report.shift = digit_shift_now;
            digit_report.alpha = dt_params.alpha;
            digit_report.obs_age_ms = ts.obs_age_ms;
        }

        snapshot::Input snap_in;
        snap_in.frame_count = frameCount;
        snap_in.fps = last_fps;
        snap_in.edges = &edges;
        snap_in.center_route = &center_route;
        snap_in.roi_top_effective = roi_top_effective;
        snap_in.near = near_pick;
        snap_in.far = far_pick;
        snap_in.measured_yellow = &measured_yellow_line;
        snap_in.yellow_confidence = stop_detector.confidence();
        snap_in.stop_phase = stop_detector.phase_code();
        // 黄线状态机诊断量（面板黄线参数 ↔ /state.yellow 一一对应）
        snap_in.yellow_armed = stop_detector.armed();
        snap_in.yellow_lost = stop_detector.lost_streak();
        snap_in.yellow_lost_target = stop_detector.lost_target();
        snap_in.yellow_events = stop_detector.event_count();
        snap_in.yellow_cooldown = stop_detector.cooldown_left();
        snap_in.yellow_reason = stop_detector.last_trigger_reason();
        snap_in.frame_cols = frame.cols;
        snap_in.frame_rows = frame.rows;
        snap_in.timing = &timing;
        snap_in.steer = &steer_terms;
        snap_in.digits = &digit_report;
        snap_in.red = &red_report;   // 红区避让（v2.6），没有红区时也传（HOLD 期间有效）
    snap_in.roundabout_state = &roundabout_sm.snapshot();   // 环岛/岔道地图状态机
        snap_in.turn = &turn_classer.state();                   // 转弯类型（/state.turn）
        snap_in.turn_last = &turn_classer.last_segment();       // 上一段结算结果
        // 盲右弯兜底（2026-12-01）：/state.blind
        {
            const auto& bs = blind_right.state();
            snap_in.blind_stage = static_cast<int>(bs.stage);
            snap_in.blind_overridden = bs.far_overridden ? 1 : 0;
            snap_in.blind_far_x = bs.far_x;
            snap_in.blind_far_y = bs.far_y;
            snap_in.blind_top_dist = bs.top_dist;
        }
        snapshot::publish(snap_in);

        frameCount++;
    }

    tta::Pool::instance().stop();   // 先停 TTA 池：worker 执行中会调用它
    digit_worker.stop();   // 必须先停：worker 持有 digit_scanner 的裸指针
    cap.release();
    control_server.stop();
    streamer.stop();
    binary_streamer.stop();
    raw_streamer.stop();
#ifdef TRACK_ROBOT_WITH_ROS
    // 退出清理：**先把所有 rclcpp 实体放掉，再 rclcpp::shutdown()**。
    // 顺序反了的话，这些 shared_ptr 的析构会跑在 rmw 已经拆掉之后，析构里还要
    // 删 datawriter / publish 最后一条消息 —— 现场日志就是：
    //   "Failed to delete datawriter" +
    //   "Error in destruction of rcl publisher handle: cannot publish data" +
    //   process has died ... exit code -11（SIGSEGV）
    // 每次 systemctl stop/restart 都会留一次假崩溃，排查时容易误判成真故障。
    gcs::action_send_fn.store(nullptr);   // 控制口线程已停，断掉指进 publisher 的函数指针
    g_action_publisher.reset();           // 与 action_publisher 同一个对象，两个引用都放
    steer_publisher.reset();
    action_publisher.reset();
    vehicle_subscription.reset();
    ros_node.reset();                     // 节点最后放：实体都挂在它下面
    rclcpp::shutdown();
#endif
    cout << "Done." << endl;
    return exit_code;
}
