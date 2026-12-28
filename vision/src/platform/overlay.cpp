// overlay.cpp — 见 overlay.hpp。 bodies 是从 capture_cv.cpp 原样搬过来的。
#include "platform/overlay.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>

#include "vision/stop_status_text.hpp"
#include "vision/map_status_text.hpp"
#include "modules/turn_class.hpp"

namespace overlay {

// 8081「转弯类型」状态字（2026-12-01）：画在「停车：XXX」同一行的右侧。
// kind：0=unknown 2=right_angle 4=big_curve；unlocked=false 时灰显「--」表示还没解锁。
// OpenCV Hershey 没有中文，用英文短标签：RA=直角（Right Angle）、BIG=大弯道、--=未定/未解锁。
// 颜色：黄=直角、紫(0,0,255)=大弯道、灰=未定；和「停车」字同高度 14px，y 与停车块对齐。
void draw_turn_status(cv::Mat& view, int kind, int unlocked, int y, int x0)
{
    if (view.empty() || view.type() != CV_8UC3) return;
    const char* text = "--";
    cv::Scalar colour(160, 160, 160);
    if (unlocked == 0) {
        text = "--";
        colour = cv::Scalar(160, 160, 160);
    } else if (kind == static_cast<int>(trackmsg::TurnKind::kRightAngle)) {
        text = "RA";     // 直角
        colour = cv::Scalar(0, 255, 255);
    } else if (kind == static_cast<int>(trackmsg::TurnKind::kBigCurve)) {
        text = "BIG";    // 大弯道
        colour = cv::Scalar(0, 0, 255);
    } else {
        text = "--";     // 未定
        colour = cv::Scalar(160, 160, 160);
    }
    // 黑底描边 + 彩色字，黑底/白底上都清楚
    cv::putText(view, text, cv::Point(x0 + 1, y + 11), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
    cv::putText(view, text, cv::Point(x0, y + 10), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                colour, 1, cv::LINE_AA);
}

void draw_polyline_underlay(cv::Mat& img, const std::vector<cv::Point>& points, cv::Scalar colour)
{
    if (img.empty() || img.type() != CV_8UC3 || points.size() < 2) return;
    cv::polylines(img, points, false, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
    cv::polylines(img, points, false, colour, 1, cv::LINE_AA);
}

// 中线：跳太大（丢行/离群）就断段，只画包含最下面那个点（离车最近）的一段，
// 顶上的碎段不画。相邻点用 1px LINE_8 连接（line 自身会裁剪越界端点）。
void draw_center_chain(cv::Mat& img, const std::vector<cv::Point>& points, cv::Scalar colour)
{
    if (img.empty() || img.type() != CV_8UC3 || points.size() < 2) return;
    std::size_t best_from = 0;
    std::size_t best_to = 0;
    int best_y = std::numeric_limits<int>::min();
    for (std::size_t begin = 0; begin < points.size();) {
        std::size_t end = begin + 1;
        while (end < points.size() &&
               std::abs(points[end].x - points[end - 1].x) <= 25 &&
               std::abs(points[end].y - points[end - 1].y) <= 4) {
            ++end;
        }
        if (points[end - 1].y > best_y) {
            best_y = points[end - 1].y;
            best_from = begin;
            best_to = end;
        }
        begin = end;
    }
    for (std::size_t i = best_from + 1; i < best_to; ++i) {
        cv::line(img, points[i - 1], points[i], colour, 1, cv::LINE_8);
    }
}

// 只在二值图上画"白/黑交界"（颜色 BGR）：
//   edges.road_boundaries = 最大连通域的外轮廓 + 障碍物等内孔轮廓，建轮廓时已按画面边框断开，
//   所以左右/上下画面边框那几行不会画出贴边的假线（ROI 在 y=roi_top 的裁剪切口同理断开）。
std::pair<int, int> draw_binary_boundaries(cv::Mat& img,
                                           const std::vector<std::vector<cv::Point>>& boundaries)
{
    if (img.empty() || img.type() != CV_8UC3) return {0, 0};
    int drawn_segments = 0;
    int drawn_points = 0;
    for (const std::vector<cv::Point>& segment : boundaries) {
        if (segment.size() < 2) continue;
        std::vector<cv::Point> simplified;
        cv::approxPolyDP(segment, simplified, 1.0, false);   // 去 1px 台阶，几何偏移 ≤1px
        if (simplified.size() < 2) continue;
        draw_polyline_underlay(img, simplified, cv::Scalar(0, 0, 255));   // 红：白/黑交界
        ++drawn_segments;
        drawn_points += static_cast<int>(simplified.size());
    }
    // 屏幕中线（车头朝向/光轴参考）——只在二值图上保留
    cv::line(img, cv::Point(img.cols / 2, 0), cv::Point(img.cols / 2, img.rows - 1),
             cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
    return {drawn_segments, drawn_points};
}

// 拐点度数（仅 8081）：绿点旁画有符号转角（左负右正），黑 2px 描边 + 绿字。
// 度数就是 /state.corner.left/right.turn_deg 那个数，现场对画面和网页能一眼对上。
void draw_corner_angle(cv::Mat& img, const trackmsg::Corner& corner)
{
    if (!corner.valid) return;
    char text[16];
    std::snprintf(text, sizeof(text), "%+d",
                  static_cast<int>(std::lround(corner.turn_deg)));
    constexpr double kFontScale = 0.35;
    int baseline = 0;
    const cv::Size text_size =
        cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, kFontScale, 1, &baseline);
    // 默认放绿点右侧偏上；贴近右边界时改放左侧，避免文字被裁掉。
    int tx = corner.x + 7;
    if (tx + text_size.width + 5 >= img.cols) {
        tx = corner.x - 7 - text_size.width - 5;
    }
    tx = std::clamp(tx, 1, std::max(1, img.cols - text_size.width - 5));
    int ty = corner.y - 6;
    ty = std::clamp(ty, text_size.height + 2, img.rows - 3);
    // 黑描边保证压在白色路面上也读得清，再叠绿字。
    cv::putText(img, text, cv::Point(tx, ty), cv::FONT_HERSHEY_SIMPLEX, kFontScale,
                cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
    cv::putText(img, text, cv::Point(tx, ty), cv::FONT_HERSHEY_SIMPLEX, kFontScale,
                cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
    // OpenCV Hershey 字体没有"°"，在文字右上角补一个小圆点。
    const cv::Point degree(tx + text_size.width + 2, ty - text_size.height + 2);
    cv::circle(img, degree, 2, cv::Scalar(0, 0, 0), -1, cv::LINE_AA);
    cv::circle(img, degree, 1, cv::Scalar(0, 255, 0), -1, cv::LINE_AA);
}

// 8081 状态字：「停车：否 / 等线 / 是」（白=未武装、黄=已武装等线、红=已判停）。
// top_y 是文本块顶行：岔道 8081 前两行已经被 HUD 占了，所以这里从第 40 行往下画。
// 分母行号与 /state.stop.top 同一个数，看画面和看网页对得上。
// 2026-11-29：blocked=1（视觉到头条件已满足、但起点里程没到）时：
//   状态字画成"等线"（黄），下面补一行橙色小字 "enc X/Y 等里程"，不再画"是"。
void draw_stop_status(cv::Mat& view, int stop_state, int top_row, int target_row, int top_y,
                      int blocked, double pulses, int pulses_need)
{
    using namespace stop_status_text;
    const Mask* word = &kFou;
    cv::Scalar colour(255, 255, 255);
    if (stop_state >= 2) {
        word = &kShi;
        colour = cv::Scalar(0, 0, 255);
    } else if (stop_state == 1) {
        word = &kDeng;
        colour = cv::Scalar(0, 255, 255);
    }
    const int y = top_y;
    int x = 4;
    const Mask* prefix[3] = {&kTing, &kChe, &kColon};
    for (const Mask* m : prefix) {
        draw_mask_text(view, *m, x + 1, y + 1, cv::Scalar(0, 0, 0));
        draw_mask_text(view, *m, x, y, colour);
        x += m->w;
    }
    draw_mask_text(view, *word, x + 1, y + 1, cv::Scalar(0, 0, 0));
    draw_mask_text(view, *word, x, y, colour);
    x += word->w;
    // 「等线」是两个字的词，只画"等"会缺半边意思
    if (stop_state == 1) {
        draw_mask_text(view, kXian, x + 1, y + 1, cv::Scalar(0, 0, 0));
        draw_mask_text(view, kXian, x, y, colour);
    }
    // 下面小的"top/目标行"诊断：一眼看出上边缘还有几行到头
    if (stop_state >= 1 && top_row >= 0) {
        char text[16];
        std::snprintf(text, sizeof(text), "%d/%d", top_row, target_row);
        cv::putText(view, text, cv::Point(4, y + kTing.h + 12), cv::FONT_HERSHEY_SIMPLEX, 0.32,
                    cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
        cv::putText(view, text, cv::Point(4, y + kTing.h + 12), cv::FONT_HERSHEY_SIMPLEX, 0.32,
                    colour, 1, cv::LINE_AA);
    }
    // 2026-11-29：视觉到头条件已满足、但"起点里程"没到（stop_final_min_pulses）：
    // 橙色补一行 "enc X/Y wait"，和"等线"区分开（OpenCV Hershey 画不了"等里程"三个字）。
    if (blocked) {
        char text[48];
        std::snprintf(text, sizeof(text), "enc %lld/%d wait",
                      static_cast<long long>(std::llround(pulses)), pulses_need);
        const int text_y = y + kTing.h + (stop_state >= 1 && top_row >= 0 ? 26 : 12);
        cv::putText(view, text, cv::Point(4, text_y), cv::FONT_HERSHEY_SIMPLEX, 0.32,
                    cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
        cv::putText(view, text, cv::Point(4, text_y), cv::FONT_HERSHEY_SIMPLEX, 0.32,
                    cv::Scalar(0, 165, 255), 1, cv::LINE_AA);
    }
}

// 8080/8081 左上角路口状态（两行中文）：路口判定 + 当前环岛阶段。
// 一行没内容就不画那一行，省得画一堆空白；两行都在时第二行紧贴第一行往下 17px。
// 颜色口径：黄=岔道 / 环岛1，绿=圆环 / 环岛2，灰=还没开始（等待里 s|speed| 没到门限）。
// 返回实际画了几行 —— 调用方据此把别的 HUD 往下让（8080 左上角还有 TGT/RED 两行）。
// 数字 0~9 的位图（"环岛1 87°" 里那两位角度用）
static const map_status_text::Mask* digit_mask(char c)
{
    using namespace map_status_text;
    switch (c) {
        case '0': return &kDigit0;
        case '1': return &kDigit1;
        case '2': return &kDigit2;
        case '3': return &kDigit3;
        case '4': return &kDigit4;
        case '5': return &kDigit5;
        case '6': return &kDigit6;
        case '7': return &kDigit7;
        case '8': return &kDigit8;
        case '9': return &kDigit9;
        default: return nullptr;
    }
}

// 8080/8081 左上角路口状态（中文位图，最多三行）：
//   第一行：路口判定「岔道 / 圆环」，还没判出来（wait/window1）时显示「等待」；
//   第二行：「环岛1」在环岛1 期间、「环岛2」在环岛2 期间，其余阶段不画；
//   第三行：**固定占第三行**，显示当前实际在用的边：左单边 / 右单边 / 双边
//           （track_mode -1/+1/0，单边黄、双边绿）。
// 返回实际占用的行数（第三行固定画，所以正常返回 3；view 非法返回 0）。
int draw_map_status(cv::Mat& view, const roundabout::Output& st, int track_mode, int top_y)
{
    if (view.empty() || view.type() != CV_8UC3) return 0;
    using namespace map_status_text;
    int y = top_y;
    int lines = 0;

    // 第一行：路口判定（岔道 / 圆环）；还没判定出来时在首帧先显示"等待"，
    // 免得上电后这块一直空着，现场分不清是"没判定"还是"没画出来"。
    const Mask* map_word[2] = {nullptr, nullptr};
    cv::Scalar map_colour(0, 255, 0);
    if (st.map == roundabout::MapKind::kFork) {
        map_word[0] = &kCha;
        map_word[1] = &kDao;
        map_colour = cv::Scalar(0, 255, 255);
    } else if (st.map == roundabout::MapKind::kCircle) {
        map_word[0] = &kYuan;
        map_word[1] = &kHuan;
        map_colour = cv::Scalar(0, 255, 0);
    } else if (st.map == roundabout::MapKind::kUnknown &&
               (st.state == roundabout::State::kWaitStart ||
                st.state == roundabout::State::kWindow1)) {
        // 还没判定（等启动 / 窗口 1 里正在找拐点）：显示"等待"，别让这一行空着
        map_word[0] = &kDeng;
        map_word[1] = &kDai;
        map_colour = cv::Scalar(160, 160, 160);
    }
    if (map_word[0] != nullptr) {
        int x = 4;
        for (const Mask* m : map_word) {
            draw_mask_text(view, *m, x + 1, y + 1, cv::Scalar(0, 0, 0));
            draw_mask_text(view, *m, x, y, map_colour);
            x += m->w + 1;
        }
        y += 17;
        ++lines;
    }

    // 第二行：环岛阶段，**只在环岛1 / 环岛2 两段里画**：
    //   ROUND1 → 环岛1；一旦转够 120° 进窗口2，环岛1 立刻撤掉（只剩"圆环"）；
    //   ROUND2 → 环岛2；再转够 120° 结束（DONE）时环岛2 也撤掉，只剩"圆环"。
    const Mask* stage_word[3] = {nullptr, nullptr, nullptr};
    cv::Scalar stage_colour(0, 255, 0);
    const bool stage1 = (st.state == roundabout::State::kRound1);
    const bool stage2 = (st.state == roundabout::State::kRound2);
    if (stage1) {
        stage_word[0] = &kHuan;
        stage_word[1] = &kDao2;
        stage_word[2] = &kDigit1;
        stage_colour = cv::Scalar(0, 255, 255);
    } else if (stage2) {
        stage_word[0] = &kHuan;
        stage_word[1] = &kDao2;
        stage_word[2] = &kDigit2;
        stage_colour = cv::Scalar(0, 255, 0);
    }
    if (stage_word[0] != nullptr) {
        int x = 4;
        for (const Mask* m : stage_word) {
            draw_mask_text(view, *m, x + 1, y + 1, cv::Scalar(0, 0, 0));
            draw_mask_text(view, *m, x, y, stage_colour);
            x += m->w + 1;
        }
        // 后面跟"这一段已累计的角度变化量"：环岛1 看 yaw1、环岛2 看 yaw2，
        // 涨到 yaw1_deg/yaw2_deg（默认 120°）就该退段，现场看这个数最直观。
        // 累加的是每帧 |Δ|（单调增、不回落），不是带符号净转角，见 roundabout.hpp。
        const double yaw_deg = std::fabs(stage2 ? st.yaw2_deg : st.yaw1_deg);
        const int shown = static_cast<int>(std::lround(std::min(yaw_deg, 999.0)));
        char buf[8];
        std::snprintf(buf, sizeof(buf), "%d", shown);
        x += 3;
        for (const char* pc = buf; *pc != '\0'; ++pc) {
            const Mask* dm = digit_mask(*pc);
            if (dm == nullptr) continue;
            draw_mask_text(view, *dm, x + 1, y + 1, cv::Scalar(0, 0, 0));
            draw_mask_text(view, *dm, x, y, stage_colour);
            x += dm->w + 1;
        }
        // 度符号：15px 位图字体里没有，画个空心小圈代替
        cv::circle(view, cv::Point(x + 1, y + 4), 2, stage_colour, 1, cv::LINE_AA);
        x += 7;
        // 再跟"圈内编码器里程"（到 round_ring_pulses_max 就强制退段的那个数）。
        // 用同色但压暗一档，和前面的角度区分开：角度是主判据，里程是兜底。
        {
            const int pulses = static_cast<int>(std::lround(std::min(st.ring_pulses, 999999.0)));
            char pbuf[12];
            std::snprintf(pbuf, sizeof(pbuf), "%d", pulses);
            const cv::Scalar dim(stage_colour[0] * 0.55, stage_colour[1] * 0.55,
                                 stage_colour[2] * 0.55);
            for (const char* pc = pbuf; *pc != '\0'; ++pc) {
                const Mask* dm = digit_mask(*pc);
                if (dm == nullptr) continue;
                draw_mask_text(view, *dm, x + 1, y + 1, cv::Scalar(0, 0, 0));
                draw_mask_text(view, *dm, x, y, dim);
                x += dm->w + 1;
            }
        }
        ++lines;
    }

    // 第三行：**固定占第三行**，显示当前"实际在用"的边：
    //   左单边 / 右单边（黄）：中线只用一侧边线（环内单边、或退环岛1后的 700ms 窗口）；
    //   双边（绿）：两侧边线都在用。
    // track_mode 由本帧逐行布线统计来（edges.used_left/used_right），不是预设值。
    const int third_y = top_y + 34;
    const Mask* mode_word[3] = {nullptr, nullptr, nullptr};
    cv::Scalar mode_colour(0, 255, 0);
    if (track_mode < 0) {
        mode_word[0] = &kZuo;
        mode_word[1] = &kDan;
        mode_word[2] = &kBian;
        mode_colour = cv::Scalar(0, 255, 255);
    } else if (track_mode > 0) {
        mode_word[0] = &kYou;
        mode_word[1] = &kDan;
        mode_word[2] = &kBian;
        mode_colour = cv::Scalar(0, 255, 255);
    } else {
        mode_word[0] = &kShuang;
        mode_word[1] = &kBian;
    }
    {
        int x = 4;
        for (const Mask* m : mode_word) {
            if (m == nullptr) continue;
            draw_mask_text(view, *m, x + 1, third_y + 1, cv::Scalar(0, 0, 0));
            draw_mask_text(view, *m, x, third_y, mode_colour);
            x += m->w + 1;
        }
    }
    return std::max(3, lines);   // 第一、三行常驻，第二行保留行位（固定第三行）
}

// 8081：二值图上画"白/黑交界"（最大连通域外轮廓 + 障碍物内孔轮廓，画面边框处已断开）
// + 红色赛道边界（可视化用）、蓝色赛道中线 + 红点（近点/前馈点）+ 绿色屏幕中线
// + 绿色拐点（左边线/右边线各一个，带转角度数）。
std::pair<int, int> draw_binary_overlay(cv::Mat& binary_preview, cv::Mat& binary_overlay,
                                        const BinaryOverlayInput& in)
{
    const trackmsg::TrackEdges& edges = *in.edges;
    cv::cvtColor(binary_preview, binary_overlay, cv::COLOR_GRAY2BGR);
    const std::pair<int, int> drawn =
        draw_binary_boundaries(binary_overlay, edges.road_boundaries);
    if (in.detected && edges.center.size() >= 2) {
        // 蓝：赛道中线（逐行中点，一个点一个点；不加拟合、不画粗）
        draw_center_chain(binary_overlay, edges.center, cv::Scalar(255, 0, 0));
    }
    // 红横线：最终停车判据用的「路上边缘」（武装后锁定窗口，线长 = 窗口宽度）
    if (edges.stop_locked && edges.stop_line_x0 >= 0 && edges.stop_line_y >= 0) {
        const int x0 = std::clamp(edges.stop_line_x0, 0, binary_overlay.cols - 1);
        const int x1 = std::clamp(edges.stop_line_x1, 0, binary_overlay.cols - 1);
        const int y = std::clamp(edges.stop_line_y, 0, binary_overlay.rows - 1);
        cv::line(binary_overlay, cv::Point(x0, y), cv::Point(x1, y), cv::Scalar(0, 0, 255), 2,
                 cv::LINE_8);
    }
    // 红点：控制真正用的两个取点（近点、前馈点），与 /state、串口下发同源
    if (in.near.valid) {
        cv::circle(binary_overlay, cv::Point(in.near.x, in.near.y), 2, cv::Scalar(0, 0, 255), -1);
    }
    if (in.far.valid) {
        cv::circle(binary_overlay, cv::Point(in.far.x, in.far.y), 2, cv::Scalar(0, 0, 255), -1);
    }
    // 拐点绿点（仅 8081）：黑底 5px + 绿色 4px，压在二值图上仍然清楚；
    // 左边线/右边线各一，旁边跟着有符号转角，见 draw_corner_angle。
    const trackmsg::Corner* corner_list[2] = {&edges.corners.left, &edges.corners.right};
    for (const trackmsg::Corner* corner : corner_list) {
        if (!corner->valid) continue;
        const cv::Point p(corner->x, corner->y);
        cv::circle(binary_overlay, p, 5, cv::Scalar(0, 0, 0), -1, cv::LINE_AA);
        cv::circle(binary_overlay, p, 4, cv::Scalar(0, 255, 0), -1, cv::LINE_AA);
        draw_corner_angle(binary_overlay, *corner);
    }
    // 左侧黑块 Γ 折角（modules/left_corner.hpp）：洋红空心圈，和上面绿点（拟合路）区分开。
    // 旁边的度数就是 /state.left_corner.bend_deg，现场对着画面和网页能一眼对上。
    if (edges.left_block_corner.valid) {
        const cv::Point p(edges.left_block_corner.x, edges.left_block_corner.y);
        cv::circle(binary_overlay, p, 7, cv::Scalar(0, 0, 0), -1, cv::LINE_AA);
        cv::circle(binary_overlay, p, 6, cv::Scalar(255, 0, 255), 2, cv::LINE_AA);
        draw_corner_angle(binary_overlay, edges.left_block_corner);
    }
    // 右上黑块向下楔形尖角（modules/right_tip.hpp）：青色圈，和洋红（左折角）、绿（拟合路）区分。
    if (edges.right_tip_corner.valid) {
        const cv::Point p(edges.right_tip_corner.x, edges.right_tip_corner.y);
        cv::circle(binary_overlay, p, 7, cv::Scalar(0, 0, 0), -1, cv::LINE_AA);
        cv::circle(binary_overlay, p, 6, cv::Scalar(255, 255, 0), 2, cv::LINE_AA);
        draw_corner_angle(binary_overlay, edges.right_tip_corner);
    }
    // 路口/环岛状态字（中文，见 draw_map_status）
    // 当前实际在用的边（逐行统计）：-1 左单边 / +1 右单边 / 0 双边
    const int track_mode = (edges.used_left && !edges.used_right) ? -1
                         : ((edges.used_right && !edges.used_left) ? 1 : 0);
    const int map_lines = draw_map_status(binary_overlay, in.round_out, track_mode, 1);
    // 停车状态字画在状态字下面（行数随环岛/单边状态变化，按实际画了几行往下让）
    draw_stop_status(binary_overlay, edges.stop_state, edges.stop_line_y, in.stop_target_row,
                     1 + map_lines * 17 + 5, edges.stop_blocked, edges.stop_pulses,
                     edges.stop_pulses_need);
    // 转弯类型（直角 / 大弯道 / 未定）：画在「停车」同一行的右侧，和停车状态对齐
    if (in.turn != nullptr) {
        const int y_line = 1 + map_lines * 17 + 5;
        // 「停车：XXX」整段大约 4 字 × 16px ≈ 64px；从 x=72 起画，留 8px 间距
        draw_turn_status(binary_overlay,
                         static_cast<int>(in.turn->kind),
                         in.turn->unlocked,
                         y_line, 72);
    }
    // 盲右弯诊断（2026-12-01）：实时编码器里程 + 偏航，画在转弯状态字右边（x=110 起）
    // 格式："E:12345 Y:87.3"（E=enc里程脉冲，Y=yaw偏航度），黄色小字
    {
        const int y_line = 1 + map_lines * 17 + 5;
        char diag[48];
        std::snprintf(diag, sizeof(diag), "E:%lld Y:%.0f",
                      static_cast<long long>(std::llround(in.mileage_pulses)),
                      in.yaw_deg);
        cv::putText(binary_overlay, diag, cv::Point(110, y_line + 11),
                    cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
        cv::putText(binary_overlay, diag, cv::Point(110, y_line + 11),
                    cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
    }
    // 岔道路径状态机（modules/fork_route.hpp）：画在"里程/偏航"下一行，青色小字
    //   R:阶段 路线 锁 偏
    //   例 "R:inj RF L1 +22" = 注入中 / 右岔道 / 左折角已锁 / 当前右偏 22px
    if (edges.route_stage != 0 || edges.route_kind != 0) {
        const char* stage = "-";
        switch (edges.route_stage) {
            case 1: stage = "tip"; break;
            case 2: stage = "rbr"; break;
            case 3: stage = "inj"; break;
            case 4: stage = "don"; break;
            default: break;
        }
        const char* kind = (edges.route_kind == 1) ? "RF" : ((edges.route_kind == 2) ? "BC" : "--");
        char rte[48];
        std::snprintf(rte, sizeof(rte), "R:%s %s L%d %+.0f", stage, kind,
                      edges.route_left_latched ? 1 : 0, edges.route_bias_px);
        const int y_line = 1 + map_lines * 17 + 5 + 13;
        cv::putText(binary_overlay, rte, cv::Point(110, y_line + 9),
                    cv::FONT_HERSHEY_SIMPLEX, 0.32, cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
        cv::putText(binary_overlay, rte, cv::Point(110, y_line + 9),
                    cv::FONT_HERSHEY_SIMPLEX, 0.32, cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
    }
    return drawn;
}

void log_frame_status(const FrameLogInput& in)
{
    using std::cout;
    using std::endl;
    const trackmsg::TrackEdges& edges = *in.edges;
    const trackmsg::SteerTerms& steer_terms = *in.steer;
    const yellow_line::Result& measured_yellow_line = *in.measured_yellow;
    const trackmsg::TrackEdges::MaskInfo& mask_info = edges.mask_info;
    if (in.detected) {
        cout << "Frame " << in.frame_count
             << " | Otsu: " << mask_info.otsu
             << " | adaptive V min: " << mask_info.vmin_eff
             << " | near gray: "
             << (mask_info.near_gray >= 0 ? std::to_string(mask_info.near_gray) : "fallback")
             << " | Road segs: " << edges.road_boundaries.size()
             << " | Center samples: " << edges.center.size()
             << " | Edges: L" << edges.left.size() << " R" << edges.right.size();
        if (in.near.valid) {
            cout << " | y=" << in.near_row << " offset: " << in.near.offset_px << " px";
        } else {
            cout << " | y=" << in.near_row << " offset: unavailable";
        }
        // 前馈偏移也打出来：只打近端的话，前馈异常导致的"突然打方向"看不到
        if (in.far.valid) {
            cout << " | y=" << in.far.y << " offset: " << in.far.offset_px << " px";
        } else {
            cout << " | y=" << in.far.y << " offset: unavailable";
        }
        cout << endl;
    } else if (!edges.road_boundaries.empty()) {
        cout << "Frame " << in.frame_count
             << " | Road found; center tracking unavailable"
             << " | Boundary segments: " << edges.road_boundaries.size() << endl;
    } else {
        cout << "Frame " << in.frame_count << " | White road region not found" << endl;
    }
    // 控制量单独一行：弯里"方向为什么打满"看这行最快——两个方位角各多少度、各出了多少力，
    // 加起来是不是打满；没人看得出远端项有没有参与（(no-far) 就是中线没测到足够远）。
    cout << "  Ctrl: far_deg=" << std::fixed << std::setprecision(1) << steer_terms.far_deg
         << " near_deg=" << steer_terms.near_deg
         << " far_term=" << steer_terms.far_term
         << " near_term=" << steer_terms.near_term
         << " cmd=" << steer_terms.command
         << (steer_terms.sat != 0 ? " (sat)" : "")
         << (steer_terms.near_valid ? "" : " (no-near)")
         << (steer_terms.far_valid ? "" : " (no-far)") << endl;
    cout << "  Yellow line: "
         << (measured_yellow_line.valid ? "detected" : "not detected")
         << " | area: " << measured_yellow_line.area << endl;
}

}   // namespace overlay