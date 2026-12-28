#pragma once
// road_runs.hpp — 普通道路掩码的逐行路段与单侧边沿布线工具
//
// 中线跟踪使用的通用路段几何能力（逐行取段、宽度、单侧布线）。
// 纯逻辑 + OpenCV Mat 读取；无动态分配（调用方复用 scratch 缓冲）。

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace road_runs {

struct Run {
    int left = 0;
    int right = 0;
    int width = 0;
};

// 提取一行里的连续白路段；段间空隙 <= gap 时并入同一段，宽度 < min_width 的碎段丢弃。
inline void row_runs(const cv::Mat& mask, int y, int min_width, int gap,
                     std::vector<Run>& out)
{
    out.clear();
    if (mask.empty() || y < 0 || y >= mask.rows) return;
    const int cols = mask.cols;
    const uchar* row = mask.ptr<uchar>(y);
    int x = 0;
    while (x < cols) {
        if (row[x] == 0) {
            ++x;
            continue;
        }
        int left = x;
        while (x < cols && row[x] != 0) ++x;
        int right = x - 1;
        while (gap > 0 && x < cols) {
            int dark = 0;
            while (x < cols && row[x] == 0 && dark <= gap) {
                ++dark;
                ++x;
            }
            if (dark > gap || x >= cols) break;
            int next_left = x;
            while (x < cols && row[x] != 0) ++x;
            int next_right = x - 1;
            if (next_right - next_left + 1 < min_width) break;
            right = next_right;
        }
        if (right - left + 1 >= min_width) {
            out.push_back({left, right, right - left + 1});
        }
    }
}

inline const Run* widest_run(const std::vector<Run>& runs)
{
    const Run* best = nullptr;
    for (const Run& run : runs) {
        if (best == nullptr || run.width > best->width) best = &run;
    }
    return best;
}

inline int run_width(const Run& run) { return run.right - run.left + 1; }

// 两侧都可见时取中点；只有一侧可见时，按车道宽模型从该侧推出中线。
//
// v2.7（2026-11-29 现场定）：单边时允许把"半宽"再减掉 single_half_reduce_px 像素 ——
// 物理含义是"让车离看得见的那条边沿近同样的距离"，左右对称（左单边 left+half、右单边
// right-half，half 一起变小）。默认 0 = 与旧版逐位一致；红区避让的走廊口径不参与
// （那边是固定 65px 走廊宽，调用方传 0）。
// 注意：减的是"最终像素"（已经乘过 normal_scale 之后），所以它不随边沿斜率放大。
inline bool center_from_sides(bool has_left, int left, bool has_right, int right,
                              int lane_width_px, int& center, double normal_scale = 1.0,
                              int single_half_reduce_px = 0)
{
    const int half_full =
        static_cast<int>(std::lround(lane_width_px * 0.5 * normal_scale));
    // 双边分支不用半宽，缩了也没意义；只有单边分支吃这个量
    const int half = std::max(12, half_full - single_half_reduce_px);
    if (has_left && has_right) {
        center = (left + right) / 2;
        return true;
    }
    if (has_left) {
        center = left + half;
        return true;
    }
    if (has_right) {
        center = right - half;
        return true;
    }
    return false;
}

// 单边斜向边沿的法向半宽修正：k = |dx/dy|，几何上法向半宽投影为 half*sqrt(1+k²)。
// gain_percent 收敛放大倍率：0 = 直接用 half（压内线最紧），100 = 完全按几何放大，
// 负数 = 比半宽更紧。k 先钳到 2.0（再陡的斜率不可信），结果钳在 0.5..2.0。
inline double normal_scale_from_slope(double k, int gain_percent)
{
    const double slope = std::clamp(std::abs(k), 0.0, 2.0);
    const double geometry = std::sqrt(1.0 + slope * slope);
    const double gain = std::clamp(gain_percent, -100, 100) / 100.0;
    return std::clamp(1.0 + (geometry - 1.0) * gain, 0.5, 2.0);
}

}  // namespace road_runs
