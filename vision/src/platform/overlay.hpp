// overlay.hpp — 8081 二值图叠加 + 每帧日志
//
// 从 capture_cv.cpp 搬出来的纯搬运：画什么、画在哪，一个像素都没改。
// 唯一的行为口径变化是**不再读全局调参表**：停车目标行、近端行号由调用方
// 每帧填进输入结构（照抄 end_stop_config_from_tuning 的做法）。
#pragma once

#include <opencv2/core.hpp>

#include <utility>
#include <vector>

#include "platform/frame_report.hpp"
#include "vision/track_edges.hpp"
#include "vision/yellow_line_detect.hpp"
#include "modules/roundabout.hpp"
#include "modules/steer_control.hpp"
#include "modules/turn_class.hpp"

namespace overlay {

// 8081 状态字中文位图：cv::putText 不支持中文，按 1bpp 掩码逐像素上色。
// 掩码类型来自 vision/stop_status_text.hpp（模板是为了不把它拖进本头文件）。
template <class MaskT>
inline void draw_mask_text(cv::Mat& img, const MaskT& mask, int x, int y,
                           const cv::Scalar& color)
{
    const cv::Vec3b bgr(static_cast<uchar>(color[0]), static_cast<uchar>(color[1]),
                        static_cast<uchar>(color[2]));
    for (int r = 0; r < mask.h; ++r) {
        const int py = y + r;
        if (py < 0 || py >= img.rows) continue;
        for (int c = 0; c < mask.w; ++c) {
            if (((mask.bits[r * mask.stride + (c >> 3)] >> (7 - (c & 7))) & 1) == 0) continue;
            const int px = x + c;
            if (px < 0 || px >= img.cols) continue;
            img.at<cv::Vec3b>(py, px) = bgr;
        }
    }
}

// 深色底线 + 彩线：白底/黑底上看起来都是同一种颜色（颜色 BGR）
void draw_polyline_underlay(cv::Mat& img, const std::vector<cv::Point>& points, cv::Scalar colour);

// 中线：跳太大就断段，只画包含最下面那个点（离车最近）的一段
void draw_center_chain(cv::Mat& img, const std::vector<cv::Point>& points, cv::Scalar colour);

// 只画"白/黑交界"，返回实际画出的段数/点数
std::pair<int, int> draw_binary_boundaries(cv::Mat& img,
                                           const std::vector<std::vector<cv::Point>>& boundaries);

// 拐点度数（仅 8081）：绿点旁画有符号转角（左负右正）
void draw_corner_angle(cv::Mat& img, const trackmsg::Corner& corner);

// 8081 状态字：「停车：否 / 等线 / 是」。top_y 是文本块顶行。
// 2026-11-29：blocked=1 表示视觉到头条件已满足、但"起点里程"（stop_final_min_pulses）没到，
// 此时不画"是"，在下面补一行 "enc X/Y · 等里程" 的英文小字（OpenCV 画不了这几个汉字）。
void draw_stop_status(cv::Mat& view, int stop_state, int top_row, int target_row, int top_y,
                      int blocked = 0, double pulses = 0.0, int pulses_need = 0);

// 8081 转弯类型状态字（2026-12-01）：画在「停车：XXX」同一行的右侧。
// kind: 0=未定 2=直角 4=大弯道；unlocked=false 时灰显 "--"。
// 用英文短标签（Hershey 无中文）：RA=直角、BIG=大弯道、--=未定/未解锁。
void draw_turn_status(cv::Mat& view, int kind, int unlocked, int y, int x0);

// 8080/8081 左上角路口状态（中文位图，最多三行）：
//   第一行：路口判定「岔道 / 圆环」，还没判出来（wait/window1）时显示「等待」；
//   第二行：「环岛1」在环岛1 期间、「环岛2」在环岛2 期间，其余阶段不画；
//   第三行：**固定第三行**，显示当前实际在用的边：左单边 / 右单边 / 双边
//           （track_mode：-1 左单边 / +1 右单边 / 0 双边；单边黄、双边绿）。
// 返回实际占用行数（正常 3），调用方可据此把别的 HUD 往下让。
int draw_map_status(cv::Mat& view, const roundabout::Output& st, int track_mode, int top_y);

struct BinaryOverlayInput {
    const trackmsg::TrackEdges* edges = nullptr;
    bool detected = false;
    trackmsg::PickPoint near;
    trackmsg::PickPoint far;
    int stop_target_row = 0;   // 原来在函数体里读 gcs::tuning.stop_top_row
    // 路口/环岛状态机本帧输出（8081 左上角两行中文状态字用，见 draw_map_status）
    roundabout::Output round_out;
    // 转弯类型（直角/大弯道/未定）本帧状态；nullptr 不画（2026-12-01）
    const trackmsg::TurnClassState* turn = nullptr;
    // 盲右弯兜底诊断（2026-12-01）：实时编码器里程 + 偏航 + 触发状态，画在「停车」同行最右侧
    double mileage_pulses = 0.0;   // 起点里程（脉冲）
    double yaw_deg = 0.0;           // 实时航向绝对值（度）
    int blind_stage = 0;            // 0=idle 1=armed 2=blind(触发)
};

// 8081：二值图上画边界 + 中线 + 两个取点红点 + 拐点绿点 + 停车状态字
std::pair<int, int> draw_binary_overlay(cv::Mat& binary_preview, cv::Mat& binary_overlay,
                                        const BinaryOverlayInput& in);

struct FrameLogInput {
    int frame_count = 0;
    bool detected = false;
    const trackmsg::TrackEdges* edges = nullptr;
    trackmsg::PickPoint near;
    trackmsg::PickPoint far;
    int near_row = 0;          // 原来在函数体里读 gcs::tuning.near_offset_y
    const yellow_line::Result* measured_yellow = nullptr;
    const trackmsg::SteerTerms* steer = nullptr;
};

void log_frame_status(const FrameLogInput& in);

}   // namespace overlay