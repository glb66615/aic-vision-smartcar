// centerline.hpp — 中线取点 / 帧间滤波 / 行内平滑 / 取点路线
//
// 从 capture_cv.cpp 搬出来的纯逻辑：输入点列 + 显式参数，输出点列，
// 不碰 OpenCV、不碰 ROS、不读全局调参表，可以直接在 host 上编单测
// （tests/test_centerline.cpp）。
//
// 点类型用模板解耦（与 modules/corner_detect.hpp 的写法一致；该模块已删除）：只要求
// 有公开的 int x / int y，以及 PointT(x, y) 构造。板端传 cv::Point。
//
// **两个方向约定，搞反取点直接失效：**
//   center / edges.center  : y **递增**（远 → 近）。get_center_x_at_y 的二分依赖它。
//   center_route           : y **递减**（近 → 远）。route_x_at 的二分依赖它。
// make_center_route 就是把前者倒过来，并在远端补一个（可能外推的）前视行点。
//
// 取整口径必须与搬出来之前一致：原来用 cvRound，它是**四舍六入五取偶**
// （ties-to-even），等价于 std::nearbyint，**不是** std::lround。
// 换成 lround 会让 .5 的情形整体偏 1px，中线会慢慢漂。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace centerline {

// 相邻行 x 跳变超过它就认为是两段不同的路，从近端往上截断
constexpr int kCutJump = 60;

// 原来直接读 gcs::tuning 的两个量，现在由调用方每帧注入
struct Params {
    int max_extrapolation_rows = 12;    // 端点外最多短外推几行
    int max_frame_to_frame_step = 30;   // 帧间平移限幅（px）
};

// 中值(3) + 三角权滑动平均。window=1 时 half=0，退化成纯中值。
inline void smooth_edge_series(const std::vector<int>& values, int window, std::vector<int>& out)
{
    const int count = static_cast<int>(values.size());
    out.assign(values.size(), 0);
    if (count == 0) return;
    // 中值(3)：先干掉单行尖刺
    std::vector<int> median(values);
    if (count >= 3) {
        for (int i = 0; i < count; ++i) {
            const int a = values[std::max(0, i - 1)];
            const int b = values[i];
            const int c = values[std::min(count - 1, i + 1)];
            median[i] = std::max(std::min(a, b), std::min(std::max(a, b), c));
        }
    }
    // 加权滑动平均：三角权重（窗口 7 → 1,2,3,4,3,2,1），中心行权最高，
    // 相位滞后比等权平均小，过弯不"推头"；两端自动缩窗
    const int half = std::max(0, window / 2);
    for (int i = 0; i < count; ++i) {
        const int lo = std::max(0, i - half);
        const int hi = std::min(count - 1, i + half);
        long long sum = 0;
        long long weight_sum = 0;
        for (int k = lo; k <= hi; ++k) {
            const int weight = half + 1 - std::abs(k - i);
            sum += static_cast<long long>(median[static_cast<std::size_t>(k)]) * weight;
            weight_sum += weight;
        }
        out[static_cast<std::size_t>(i)] =
            static_cast<int>(std::lround(static_cast<double>(sum) / weight_sum));
    }
}

// Savitzky-Golay（二次、对称窗口、两端自动缩窗）：逐点局部二次最小二乘取 t=0 处的值。
// 直的地方还是直的，只有拐角被拉成圆弧，不会像整段拟合那样自己造曲率；window<5 不平滑。
inline std::vector<int> savgol_smooth(const std::vector<int>& values, int window)
{
    const int count = static_cast<int>(values.size());
    std::vector<int> out(values);
    if (count < 5 || window < 5) return out;
    const int half_max = std::max(1, window / 2);
    for (int i = 0; i < count; ++i) {
        const int half = std::min(half_max, std::min(i, count - 1 - i));
        if (half < 2) continue;
        double s0 = 0.0, s2 = 0.0, s4 = 0.0, sy = 0.0, stty = 0.0;   // 对称窗口 Σt=0，法方程解耦
        for (int t = -half; t <= half; ++t) {
            const double v = values[static_cast<std::size_t>(i + t)];
            const double tt = static_cast<double>(t);
            s0 += 1.0;
            s2 += tt * tt;
            s4 += tt * tt * tt * tt;
            sy += v;
            stty += v * tt * tt;
        }
        const double det = s0 * s4 - s2 * s2;
        if (std::abs(det) < 1e-9) continue;
        out[static_cast<std::size_t>(i)] = static_cast<int>(std::lround((s4 * sy - s2 * stty) / det));
    }
    return out;
}

// 在 y 递增的中线上取第 y 行的 x（行间线性插值）。
// 落在两端之外时默认失败；allow_short_extrapolation 时只允许沿端点斜率短外推，
// 且外推结果必须还在画幅内——否则远端取点会顺着斜率飞出画面。
template <typename PointT>
bool get_center_x_at_y(const std::vector<PointT>& center, int y, int frame_width, int& x,
    const Params& p = Params{}, bool allow_short_extrapolation = false,
    bool* extrapolated = nullptr)
{
    if (extrapolated != nullptr) *extrapolated = false;
    if (center.empty()) return false;
    if (y < center.front().y || y > center.back().y) {
        if (!allow_short_extrapolation || center.size() < 2) return false;
        const bool above_first = y < center.front().y;
        const PointT& first = above_first ? center[0] : center[center.size() - 2];
        const PointT& second = above_first ? center[1] : center.back();
        const int end_y = above_first ? first.y : second.y;
        if (std::abs(y - end_y) > p.max_extrapolation_rows || first.y == second.y) {
            return false;
        }
        const double slope = static_cast<double>(second.x - first.x) / (second.y - first.y);
        const int projected_x = static_cast<int>(std::nearbyint(first.x + slope * (y - first.y)));
        if (projected_x < 0 || projected_x >= frame_width) return false;
        x = projected_x;
        if (extrapolated != nullptr) *extrapolated = true;
        return true;
    }
    const auto upper = std::lower_bound(
        center.begin(), center.end(), y,
        [](const PointT& point, int target_y) { return point.y < target_y; });
    if (upper == center.end()) return false;
    if (upper->y == y) { x = upper->x; return true; }
    if (upper == center.begin()) return false;
    const PointT& lower = *(upper - 1);
    const double ratio = static_cast<double>(y - lower.y) / (upper->y - lower.y);
    x = static_cast<int>(std::nearbyint(lower.x + ratio * (upper->x - lower.x)));
    return true;
}

// 帧间时间滤波：先在 y 方向插值，再按"帧间最大步长"钳住并做低通（单帧跳变不直接进输出）
template <typename PointT>
std::vector<PointT> smooth_center_path(const std::vector<PointT>& measured,
    const std::vector<PointT>& previous, int frame_width, double alpha,
    const Params& p = Params{})
{
    if (measured.size() < 2) return {};
    std::vector<PointT> filtered;
    filtered.reserve(static_cast<std::size_t>(measured.back().y - measured.front().y + 1));
    for (int y = measured.front().y; y <= measured.back().y; ++y) {
        int measured_x = 0;
        if (!get_center_x_at_y(measured, y, frame_width, measured_x, p)) continue;
        int previous_x = 0;
        int output_x = measured_x;
        if (get_center_x_at_y(previous, y, frame_width, previous_x, p)) {
            measured_x = std::clamp(measured_x, previous_x - p.max_frame_to_frame_step,
                                    previous_x + p.max_frame_to_frame_step);
            output_x = static_cast<int>(
                std::nearbyint(alpha * measured_x + (1.0 - alpha) * previous_x));
        }
        filtered.push_back(PointT(std::clamp(output_x, 0, frame_width - 1), y));
    }
    return filtered;
}

// 行内平滑：从离车最近那行往上，遇大跳变/断行截断 → 相邻行限幅 → 中值(3) → SG 二次拟合。
template <typename PointT>
std::vector<PointT> smooth_center_series(const std::vector<PointT>& center, int jump_limit,
    int window)
{
    if (center.size() < 3) return center;
    std::size_t first = 0;
    for (std::size_t i = center.size() - 1; i > 0; --i) {
        if (center[i].y != center[i - 1].y + 1 ||
            std::abs(center[i].x - center[i - 1].x) > kCutJump) {
            first = i;
            break;
        }
    }
    if (first >= center.size() - 2) return center;   // 截完太短就不截
    const std::vector<PointT> chain(center.begin() + static_cast<long>(first), center.end());
    std::vector<int> xs(chain.size());
    std::transform(chain.begin(), chain.end(), xs.begin(),
                   [](const PointT& point) { return point.x; });
    for (int i = static_cast<int>(xs.size()) - 2; i >= 0; --i) {   // 越靠近车越可信
        xs[static_cast<std::size_t>(i)] = std::clamp(
            xs[static_cast<std::size_t>(i)],
            xs[static_cast<std::size_t>(i) + 1] - jump_limit,
            xs[static_cast<std::size_t>(i) + 1] + jump_limit);
    }
    std::vector<int> medianed;
    smooth_edge_series(xs, 1, medianed);   // 中值(3)，不再滑动平均
    const std::vector<int> smoothed = savgol_smooth(medianed, window);
    std::vector<PointT> out(chain.size());
    for (std::size_t i = 0; i < chain.size(); ++i) {
        out[i] = PointT(smoothed[i], chain[i].y);
    }
    return out;
}

// 把 y 递增的中线翻成 y 递减的"取点路线"，并在远端补一个前视行点。
// 前视行取不到时只让前馈点失效，别把近端点一起作废（否则赛道尽头两个点一起消失）。
template <typename PointT>
std::vector<PointT> make_center_route(const std::vector<PointT>& center, int frame_width,
    int frame_height, int forward_row, const Params& p = Params{})
{
    if (center.empty()) return {};
    int route_end_x = 0;
    const bool has_forward_end =
        get_center_x_at_y(center, forward_row, frame_width, route_end_x, p, true);
    std::vector<PointT> route;
    route.reserve(center.size() + 2);
    // 从实测中心线底部起点画到画面最底行（含 y=height-1，上位机的绿色 y 轴到 240 也能对上）
    for (auto it = center.rbegin(); it != center.rend(); ++it) {
        if (it->y < frame_height && it->y > forward_row) route.push_back(*it);
    }
    if (has_forward_end) route.push_back(PointT(route_end_x, forward_row));
    return route;
}

// center_route 的 y 严格递减，二分找离 target_y 最近的点，差距 >2 行判无效。
// out_y 回传"实际取到的那一行"：方位角要的是真实的 dy，中线不到前视行时
// （急弯里中线提前出画）取到的点比 target_y 更近，用 target_y 算角会把角度算小。
template <typename PointT>
bool route_x_at(const std::vector<PointT>& center_route, int target_y, int& out_x,
    int* out_y = nullptr)
{
    if (center_route.empty()) return false;
    auto it = std::lower_bound(center_route.begin(), center_route.end(), target_y,
        [](const PointT& pt, int y) { return pt.y > y; });
    const PointT* best = nullptr;
    int best_dy = std::numeric_limits<int>::max();
    if (it != center_route.end()) {
        best = &*it;
        best_dy = std::abs(it->y - target_y);
    }
    if (it != center_route.begin()) {
        const PointT& above = *(it - 1);
        const int dy = std::abs(above.y - target_y);
        if (dy < best_dy) {
            best = &above;
            best_dy = dy;
        }
    }
    if (best == nullptr || best_dy > 2) return false;
    out_x = best->x;
    if (out_y != nullptr) *out_y = best->y;
    return true;
}

}   // namespace centerline