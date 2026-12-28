#pragma once
// right_tip.hpp —— 右上黑块"向下楔形尖角"检测（2026-12-01）
//
// 目标：画面右上那块黑区（路口右侧的障碍/墙体）的**向下尖点**。
//   左臂近垂直、右臂斜向上（−25~−50°），两条臂相交成一个尖。实测转角约 121°。
//
// 为什么不能复用 left_corner.hpp：
//   那套找的是"水平上边缘 + 近垂直右侧边"的 L 角。右上的块**没有水平上边缘**
//   （它的上边就是画面顶，被裁掉），也**没有近垂直的右侧边**（右边是 −37° 斜线）。
//   实测把左折角检测器镜像到右半区：y_top 落在画面顶（HUD 下沿），取到的是画面边框。
//
// 判据（换个找法，骨架不变）：
//   1) 每列取最下黑像素 y_bot(x) —— 尖点就是 y_bot 的局部最大；
//   2) 尖点左侧若干行取最左黑像素 → 拟合左臂 x = m1·y + b1；
//   3) 尖点右侧若干列取 y_bot → 拟合右臂 y = m2·x + b2；
//   4) 两线求交 = 亚像素尖点；转角 = 右臂走向 − 左臂走向。
//   守卫：尖点不贴底/不太靠上、必须是局部最大、右臂不能碰到画面底（避开右下另一块）、
//        右臂相邻列跳变上限、两条臂的倾角上限、交点与尖点列的距离上限。
//
// 掩码极性：edges.mask 是 255 = 路面、0 = 黑块，所以默认 block_value = 0。
//
// 现场实测（2026-12-01，板端 8081 实帧 121 帧连续，ROI 坐标 y = 整图 y - 50）：
//   尖点 (178.6, 113.0) ±0.3 px，转角 120.9° ±0.7°，左臂 5.9°、右臂 −36.8°，命中 121/121。
//   开销：与 left_corner 同量级，约 30~50 µs/帧。
//
// 纯观测：只进 8081 和 /state，不参与控制律。

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace right_tip {

struct Params {
    // 搜索范围：默认全宽（0/0 = 由 edge_margin 自动取边界）。
    // v2（2026-12-01 晚）：原来写死 x∈[150,250]，结果车一转这个尖角移到 x≈120 就丢了。
    // 现在全宽扫，靠"形状守卫"挑出真正的向下尖点，不再绑位置。
    int x_lo = 0;                // 0 = 画面左边缘 + edge_margin
    int x_hi = 0;                // 0 = 画面右边缘 - edge_margin
    int edge_margin = 12;        // 贴边这么多列不参与（画面边框不是真边）
    int min_tip_y = 40;          // 尖点最小行（太靠上说明碰到画面顶）
    int bottom_margin = 3;       // 尖点离 ROI 底边至少这么多行
    int left_arm_span = 90;      // 左臂向右搜索的横向范围（防止抓到远处另一个块）
    int v_rows = 60;             // 左臂拟合行数
    int v_skip = 4;              // 尖点上方跳过几行（避开圆角）
    int h_cols = 60;             // 右臂拟合列数
    int h_skip = 4;              // 尖点右侧跳过几列
    int min_pts = 15;            // 每条臂最少点数
    // 尖点是 10px 左右的平台（实测 x=178..187 都在 y≈109），所以局部最大用远距离校验：
    // 左右各 local_max_span 列处必须比尖点低至少 local_max_drop 行，否则不算"尖"
    int local_max_span = 10;
    int local_max_drop = 4;
    int max_step_px = 40;        // 右臂相邻列 y_bot 跳变上限（超过=碰到别的东西）
    double max_left_tilt = 70.0;   // 左臂相对竖直的倾角上限（度）；v2 从 25 放宽，靠两臂夹角把关
    double max_right_slope = 70.0;  // 右臂相对水平的倾角上限（度）；v2 从 60 放宽
    double turn_min = 80.0;      // 转角下限（度）
    double turn_max = 160.0;     // 转角上限
    double corner_gap_max = 12.0; // 交点与尖点列的距离上限（px）
    int confirm_frames = 3;
    int hold_frames = 3;
    std::uint8_t block_value = 0;  // edges.mask：255=路面，0=黑块
};

struct Corner {
    bool valid = false;
    double x = 0.0;      // 亚像素尖点（ROI 坐标）
    double y = 0.0;
    double turn_deg = 0.0;    // 转角（左臂走向 → 右臂走向），约 121°
    int tip_x = 0, tip_y = 0; // 整数尖点（诊断）
    double left_tilt_deg = 0.0;
    double right_slope_deg = 0.0;
};

namespace detail {

inline bool fit_line(const std::vector<double>& X, const std::vector<double>& Y,
                     double& m, double& b)
{
    const std::size_t n = X.size();
    if (n < 2 || Y.size() != n) return false;
    double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        sx += X[i]; sy += Y[i]; sxx += X[i] * X[i]; sxy += X[i] * Y[i];
    }
    const double d = static_cast<double>(n) * sxx - sx * sx;
    if (std::fabs(d) < 1e-9) return false;
    m = (static_cast<double>(n) * sxy - sx * sy) / d;
    b = (sy - m * sx) / static_cast<double>(n);
    return std::isfinite(m) && std::isfinite(b);
}

inline double deg(double rad) { return rad * (180.0 / 3.14159265358979323846); }

}  // namespace detail

class Detector {
public:
    explicit Detector(Params p = Params{}) : p_(p) {}

    void set_params(const Params& p) { p_ = p; }
    const Params& params() const { return p_; }
    void reset() { hits_ = 0; misses_ = 0; have_ = false; last_ = Corner{}; }

    // mask：ROI 尺寸单通道掩码，默认 0 = 黑块、255 = 路面
    Corner update(const std::uint8_t* mask, int rows, int cols, int stride)
    {
        const Corner raw = detect(mask, rows, cols, stride);
        if (raw.valid) { ++hits_; misses_ = 0; }
        else { ++misses_; hits_ = 0; }
        if (raw.valid && hits_ >= std::max(1, p_.confirm_frames)) {
            last_ = raw;
            have_ = true;
            return last_;
        }
        if (!raw.valid && have_ && misses_ <= p_.hold_frames) {
            Corner held = last_;
            held.valid = true;
            return held;
        }
        return Corner{};
    }

    Corner detect(const std::uint8_t* mask, int rows, int cols, int stride) const
    {
        Corner out;
        if (!mask || rows < 60 || cols < 60) return out;
        const std::uint8_t blk = p_.block_value;
        const int x_lo = std::max(p_.x_lo, p_.edge_margin);
        const int x_hi = std::min(p_.x_hi > 0 ? p_.x_hi : cols, cols - p_.edge_margin);
        if (x_hi - x_lo < 20) return out;

        const int bottom_ok = rows - 1 - p_.bottom_margin;

        // ---- 1) 每列最下黑像素 ----
        const int span = x_hi - x_lo;
        std::vector<int> ybot(static_cast<std::size_t>(span), -1);
        for (int i = 0; i < span; ++i) {
            const int x = x_lo + i;
            for (int y = rows - 1; y >= 0; --y) {
                if (mask[static_cast<std::size_t>(y) * stride + x] == blk) { ybot[i] = y; break; }
            }
        }

        // ---- 2) 尖点 = y_bot 的局部最大 ----
        int best = -1, best_y = -1;
        for (int i = 0; i < span; ++i) {
            const int y = ybot[i];
            if (y < p_.min_tip_y || y > bottom_ok) continue;
            const bool has_l = (i - p_.local_max_span >= 0) && ybot[i - p_.local_max_span] >= 0;
            const bool has_r = (i + p_.local_max_span < span) && ybot[i + p_.local_max_span] >= 0;
            if (!has_l || !has_r) continue;   // 窗口两端附近不判（可能是窗口截断，不是尖）
            if (ybot[i - p_.local_max_span] > y - p_.local_max_drop) continue;
            if (ybot[i + p_.local_max_span] > y - p_.local_max_drop) continue;
            if (y > best_y) { best_y = y; best = i; }
        }
        if (best < 0) return out;
        const int tip_x = x_lo + best;

        // ---- 3) 左臂：尖点上方各行最左黑像素 ----
        std::vector<double> ly, lx;
        const int y_from = std::max(0, best_y - p_.v_rows);
        const int x_scan_from = std::max(x_lo, tip_x - p_.left_arm_span);
        for (int y = y_from; y <= best_y - p_.v_skip; ++y) {
            int x = -1;
            for (int xx = x_scan_from; xx <= std::min(cols - 1, tip_x + 2); ++xx) {
                if (mask[static_cast<std::size_t>(y) * stride + xx] == blk) { x = xx; break; }
            }
            if (x >= 0) { ly.push_back(static_cast<double>(y)); lx.push_back(static_cast<double>(x)); }
        }
        if (static_cast<int>(lx.size()) < p_.min_pts) return out;

        // ---- 4) 右臂：尖点右侧各列 y_bot ----
        std::vector<double> rx, ry;
        const int x_from = tip_x + p_.h_skip;
        const int x_to = std::min(x_hi, tip_x + p_.h_cols);
        int prev = -1;
        for (int x = x_from; x < x_to; ++x) {
            const int y = ybot[static_cast<std::size_t>(x - x_lo)];
            if (y < 0) break;
            if (y > bottom_ok) break;                      // 碰到画面底 → 这边不是臂
            if (prev >= 0 && std::abs(y - prev) > p_.max_step_px) break;
            rx.push_back(static_cast<double>(x));
            ry.push_back(static_cast<double>(y));
            prev = y;
        }
        if (static_cast<int>(rx.size()) < p_.min_pts) return out;

        // ---- 5) 拟合与求交 ----
        double m1 = 0.0, b1 = 0.0;   // 左臂: x = m1*y + b1
        double m2 = 0.0, b2 = 0.0;   // 右臂: y = m2*x + b2
        if (!detail::fit_line(ly, lx, m1, b1)) return out;
        if (!detail::fit_line(rx, ry, m2, b2)) return out;

        const double left_tilt = detail::deg(std::atan(m1));
        const double right_slope = detail::deg(std::atan(m2));
        if (std::fabs(left_tilt) > p_.max_left_tilt) return out;
        if (std::fabs(right_slope) > p_.max_right_slope) return out;

        const double den = 1.0 - m1 * m2;
        if (std::fabs(den) < 0.05) return out;
        const double cx = (m1 * b2 + b1) / den;
        const double cy = m2 * cx + b2;
        if (cx < static_cast<double>(x_lo) || cx > static_cast<double>(x_hi)) return out;
        if (std::fabs(cx - static_cast<double>(tip_x)) > p_.corner_gap_max) return out;
        if (std::fabs(cy - static_cast<double>(best_y)) > 12.0) return out;

        const double a_l = std::atan2(1.0, m1);   // 左臂向下
        const double a_r = std::atan2(m2, 1.0);   // 右臂向右
        double turn = detail::deg(a_r - a_l);
        while (turn <= -180.0) turn += 360.0;
        while (turn > 180.0) turn -= 360.0;
        const double turn_abs = std::fabs(turn);
        if (turn_abs < p_.turn_min || turn_abs > p_.turn_max) return out;

        // 位置用"平台中心"而不是两臂交点：尖点是 10 px 宽的圆钝平台，外推交点会掉到
        // 平台下面 5~8 px（旧位置实测偏 5 px、当前位置偏 8 px），画在画面上看着是错的。
        // 交点仍然保留，只用来校验两条臂确实在尖点附近相交。
        int i0 = best, i1 = best;
        while (i0 - 1 >= 0 && ybot[static_cast<std::size_t>(i0 - 1)] >= best_y - 2) --i0;
        while (i1 + 1 < span && ybot[static_cast<std::size_t>(i1 + 1)] >= best_y - 2) ++i1;
        const double tip_cx = static_cast<double>(x_lo) + 0.5 * static_cast<double>(i0 + i1);

        out.valid = true;
        out.x = tip_cx;
        out.y = static_cast<double>(best_y);
        out.turn_deg = turn_abs;
        out.tip_x = tip_x;
        out.tip_y = best_y;
        out.left_tilt_deg = left_tilt;
        out.right_slope_deg = right_slope;
        return out;
    }

private:
    Params p_;
    int hits_ = 0;
    int misses_ = 0;
    bool have_ = false;
    Corner last_;
};

}  // namespace right_tip
