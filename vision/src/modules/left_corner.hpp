#pragma once
// left_corner.hpp —— 左侧黑块 Γ 折角的专用检测（2026-12-01）
//
// 只做一件事：在道路掩码里找到"上边缘近水平 + 右边缘近垂直"的黑块折角，
// 输出亚像素角点与折角角度。不依赖 OpenCV / ROS，纯头文件，可直接单测。
//
// 为什么不复用 corner_detect（956 行那套）：
//   它的输入是"逐行一个边沿点"。上边缘是水平线，逐行采样里根本不存在，
//   只剩近垂直的右边缘（实测只转 5~9°），远低于 12° 门限；而且边沿点还要过
//   road_params.edge_jump_limit(8px/行) 的限幅，单行 60+ px 的大跳变会被钳成缓坡。
//   实测同一帧：右侧平滑弧被误报 -28° 拐点，左侧真折角零响应。
//
// 掩码极性：build_road_mask 产出的 edges.mask 是 255 = 路面、0 = 黑块（非路面），
//   所以默认 block_value = 0。若传入的掩码是"黑块为 255"，把 block_value 设成 255 即可。
//
// 现场实测（板端 8081 实帧，91 帧连续）：
//   角点 (68.7, 112.4) ±0.1 px，折角 104.0° ±0.3°，命中 91/91。
//   代价：只扫左区约 90×240 = 2.2 万像素，单帧 ~1.3 µs（PC）/ 数十 µs（Zero 2W），
//   对比 findContours 的 1~3 ms 可以忽略。
//
// ---- v2（2026-12-01 晚，现场"左窗口拐点识别不了"）----
// 现场现象：车再往前贴近后，左块右边缘整体右移，折角从 x≈69 跑到 x≈118，
//   而 x_half=90 的扫描窗把它切在窗外 —— 逐行最右黑像素被钳在 89，
//   直接撞上"右侧没留白"守卫（x_c > xh-1-x_margin）后 return，一帧都出不来。
// 改法（两段式，窄窗优先，保证老姿态结果一模一样）：
//   1) 先用 x_half_narrow(90) 扫一遍：老姿态命中的帧走的就是这条路，行为不变；
//   2) 窄窗失败（含被窗口钳住的情况）再用 x_half(160) 重扫，覆盖到画面中线，
//      这样折角 x∈[73, 156] 都能测；
//   3) 水平臂搜索带 h_band 由 ±5 放宽到 ±8：上边缘在角点附近仍有 5~8° 倾斜时，
//      ±5 会漏掉远离角点的列（实测跨度只有 15 列 < min_h_span=20 而误判失败）。
//   两段都失败时 reject 里带"宽窗"的原因，reject_narrow 带窄窗的原因，便于判断
//   是"真没有折角"还是"窗口切到了"。
//
// 算法（5 步，无迭代）：
//   1) 逐行统计左区(x < x_half)黑像素数，连续 row_run 行 >= min_run 的最上一行 = y_top；
//   2) 第 y_top 行最右黑像素 = 角点粗定位 x_c；
//   3) 竖直臂：y_top+v_skip 起连续 v_rows 行，每行最右黑像素 → 拟合 x = m2*y + b2；
//   4) 水平臂：x_c-h_cols .. x_c-h_skip 每一列，在 y_top±h_band 内的最上黑像素
//      → 拟合 y = m1*x + b1；
//   5) 两直线求交 = 亚像素角点；折角 = 右边缘走向(下) − 上边缘走向(右)。
//   守卫：上边缘不贴 ROI 顶边、角点右侧留白、竖直臂有效行比例、水平臂点数与跨度、
//        两条边倾角上限、交点落在 y_top±corner_y_tol 内。
//   最后过帧间确认（confirm/hold）：连续 confirm_frames 帧才报 valid，
//   丢失后 hold_frames 帧内沿用上一帧位置，避免显示抖动。
//
// 每一步的失败原因都记在 Corner::reject（0=成功），Corner 里同时留了
// y_top / x_corner / v_ratio / h_pts / h_span / 两条边倾角，出问题不用重编译就能定位。

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace left_corner {

// 失败原因（Corner::reject）。顺序即检测顺序，第一个不满足的就是它。
enum Reject : int {
    kOk = 0,          // 成功
    kNoTop = 1,       // 找不到上边缘（左区没有连续 row_run 行够黑）
    kTopEdge = 2,     // 上边缘贴 ROI 顶边（像是被裁掉的，不是真折角）
    kXcLeft = 3,      // 角点太靠左（左侧没有空间拟合水平臂）
    kXcRight = 4,     // 角点右侧没留白 = 满幅黑（或折角被窗口切掉了）
    kVRatio = 5,      // 竖直臂有效行比例不足
    kHPts = 6,        // 水平臂有效列数不足
    kHSpan = 7,       // 水平臂跨度不足（多半是"没有上边缘"的竖条）
    kFit = 8,         // 直线拟合退化
    kTilt = 9,        // 某条边倾角超过 max_tilt_deg
    kXsec = 10,       // 两条直线交点退化 / 跑出允许范围
};

inline const char* reject_name(int r)
{
    switch (r) {
        case kOk: return "ok";
        case kNoTop: return "no_top";
        case kTopEdge: return "top_edge";
        case kXcLeft: return "xc_left";
        case kXcRight: return "xc_right";
        case kVRatio: return "v_ratio";
        case kHPts: return "h_pts";
        case kHSpan: return "h_span";
        case kFit: return "fit";
        case kTilt: return "tilt";
        case kXsec: return "xsec";
        default: return "?";
    }
}

struct Params {
    int x_half = 160;            // 第二段（放宽后）的左区宽度：覆盖到画面中线
    int x_half_narrow = 90;      // 第一段的左区宽度（老姿态实测窗）
    bool widen_on_fail = true;   // false = 只用 x_half（单段），调试对比用
    int min_run = 15;            // 上边缘判据：该行左区至少这么多黑像素
    int row_run = 3;             // 连续这么多行都满足才算上边缘（抗孤立噪点）
    int h_cols = 40;             // 水平臂拟合用列数
    int h_skip = 4;              // 角点左侧跳过几列（避开圆角污染）
    int h_band = 5;              // 水平臂每列在 y_top±h_band 内找最上黑像素
    int v_rows = 40;             // 竖直臂拟合用行数
    int v_skip = 3;              // 角点下方跳过几行（避开圆角）
    int min_h_pts = 8;           // 水平臂最少有效列数
    int min_h_span = 20;         // 水平臂最少跨度（列），挡住"没有上边缘"的竖条
    int min_y_top = 3;           // 上边缘不能贴 ROI 顶边（贴边 = 被裁掉，不是真边）
    int x_margin = 3;            // 角点右侧至少留这么多列白（挡住满幅黑）
    double v_ratio_min = 0.8;    // 竖直臂有效行比例下限
    double max_tilt_deg = 35.0;  // 两条边相对水平/竖直的倾角上限
    double corner_y_tol = 6.0;   // 交点允许偏离 y_top 的行数
    int confirm_frames = 3;      // 连续多少帧才确认
    int hold_frames = 3;         // 丢失后保持多少帧
    // 掩码极性：edges.mask 是"255 = 路面"，黑块为 0
    std::uint8_t block_value = 0;
};

struct Corner {
    bool valid = false;          // 过了帧间确认才会 true
    bool confirmed = false;      // 诊断：本次输出是"已确认"还是"沿用上一帧"
    double x = 0.0;              // 亚像素角点（ROI 坐标，未加 roi_top）
    double y = 0.0;
    double bend_deg = 0.0;       // 折角：上边缘走向 → 右边缘走向的转角（0~180）
    int y_top = 0;               // 诊断：粗定位
    int x_corner = 0;            // 诊断：角点粗定位（被窗口钳住时会等于窗边）
    double top_tilt_deg = 0.0;   // 上边缘相对水平（+ 向右抬升）
    double right_tilt_deg = 0.0; // 右边缘相对竖直（+ 向右偏）
    double v_ratio = 0.0;        // 竖直臂有效行比例
    int h_pts = 0;               // 诊断：水平臂有效列数
    double h_span = 0.0;         // 诊断：水平臂跨度
    int reject = kOk;            // 失败原因（kOk=成功）
    int reject_narrow = kOk;     // 两段式里"窄窗那一段"的失败原因
    int x_half_used = 0;         // 实际命中的窗口宽度（0 = 两段都没命中）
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

    // mask：ROI 尺寸单通道掩码；stride 是每行字节数。默认 0 = 黑块、255 = 路面。
    Corner update(const std::uint8_t* mask, int rows, int cols, int stride)
    {
        const Corner raw = detect(mask, rows, cols, stride);
        if (raw.valid) {
            ++hits_;
            misses_ = 0;
        } else {
            ++misses_;
            hits_ = 0;
        }
        if (raw.valid && hits_ >= std::max(1, p_.confirm_frames)) {
            last_ = raw;
            last_.confirmed = true;
            have_ = true;
            return last_;
        }
        // 失去确认但还在保持窗口内：沿用上一帧位置，避免显示抖动
        if (!raw.valid && have_ && misses_ <= p_.hold_frames) {
            Corner held = last_;
            held.valid = true;
            held.reject = kOk;
            return held;
        }
        // 其余情况一律不报 valid；但把这一帧的中间量带出去，方便现场定位
        Corner out = raw;
        out.valid = false;
        return out;
    }

    // 单帧检测（不含帧间确认）
    Corner detect(const std::uint8_t* mask, int rows, int cols, int stride) const
    {
        if (!mask || rows < 24 || cols < 24) {
            Corner out;
            out.reject = kNoTop;
            return out;
        }
        const bool two_stage = p_.widen_on_fail && p_.x_half_narrow < p_.x_half;
        if (!two_stage) {
            Corner out = detect_window(mask, rows, cols, stride, p_.x_half);
            out.x_half_used = out.valid ? p_.x_half : 0;
            return out;
        }
        // 第一段：窄窗 x_half_narrow（参数与 v1 完全一致，老姿态结果逐位相同）
        Corner narrow = detect_window(mask, rows, cols, stride, p_.x_half_narrow);
        if (narrow.valid) {
            narrow.x_half_used = p_.x_half_narrow;
            return narrow;
        }
        // 第二段：窄窗失败 → 放宽到画面中线重扫（只改窗口，其它判据一律不动）
        Corner wide = detect_window(mask, rows, cols, stride, p_.x_half);
        wide.reject_narrow = narrow.reject;
        wide.x_half_used = wide.valid ? p_.x_half : 0;
        return wide;
    }

private:
    // 单窗口检测：xh 是本段允许搜索的列数上限
    Corner detect_window(const std::uint8_t* mask, int rows, int cols, int stride,
                         int xh_in) const
    {
        Corner out;
        const int xh = std::min(xh_in, cols);
        const std::uint8_t blk = p_.block_value;

        auto row_black = [&](int y) {
            const std::uint8_t* r = mask + static_cast<std::size_t>(y) * stride;
            int n = 0;
            for (int x = 0; x < xh; ++x) n += (r[x] == blk) ? 1 : 0;
            return n;
        };

        // ---- 1) 上边缘首行 ----
        int y_top = -1;
        for (int y = 0; y + p_.row_run <= rows; ++y) {
            bool ok = true;
            for (int k = 0; k < p_.row_run; ++k) {
                if (row_black(y + k) < p_.min_run) { ok = false; break; }
            }
            if (ok) { y_top = y; break; }
        }
        if (y_top < 0) { out.reject = kNoTop; return out; }
        out.y_top = y_top;
        if (y_top < p_.min_y_top) { out.reject = kTopEdge; return out; }

        // ---- 2) 角点粗定位 ----
        int x_c = -1;
        {
            const std::uint8_t* r = mask + static_cast<std::size_t>(y_top) * stride;
            for (int x = xh - 1; x >= 0; --x) {
                if (r[x] == blk) { x_c = x; break; }
            }
        }
        if (x_c < p_.h_skip + 2) { out.reject = kXcLeft; return out; }
        out.x_corner = x_c;
        if (x_c > xh - 1 - p_.x_margin) { out.reject = kXcRight; return out; }  // 满幅黑

        // ---- 3) 竖直臂 ----
        std::vector<double> vx, vy;
        vx.reserve(static_cast<std::size_t>(p_.v_rows));
        vy.reserve(static_cast<std::size_t>(p_.v_rows));
        for (int y = y_top + p_.v_skip;
             y < std::min(rows, y_top + p_.v_skip + p_.v_rows); ++y) {
            const std::uint8_t* r = mask + static_cast<std::size_t>(y) * stride;
            int x = -1;
            for (int xx = xh - 1; xx >= 0; --xx) {
                if (r[xx] == blk) { x = xx; break; }
            }
            if (x >= 0) {
                vx.push_back(static_cast<double>(x));
                vy.push_back(static_cast<double>(y));
            }
        }
        const auto v_need = static_cast<std::size_t>(p_.v_rows * p_.v_ratio_min);
        if (vx.size() < v_need) {
            out.v_ratio = static_cast<double>(vx.size()) / static_cast<double>(p_.v_rows);
            out.reject = kVRatio;
            return out;
        }
        out.v_ratio = static_cast<double>(vx.size()) / static_cast<double>(p_.v_rows);

        // ---- 4) 水平臂 ----
        std::vector<double> hx, hy;
        const int x_lo = std::max(0, x_c - p_.h_cols);
        const int x_hi = x_c - p_.h_skip;
        const int y_lo = std::max(0, y_top - p_.h_band);
        const int y_hi = std::min(rows - 1, y_top + p_.h_band);
        for (int x = x_lo; x < x_hi; ++x) {
            for (int y = y_lo; y <= y_hi; ++y) {
                if (mask[static_cast<std::size_t>(y) * stride + x] == blk) {
                    hx.push_back(static_cast<double>(x));
                    hy.push_back(static_cast<double>(y));
                    break;
                }
            }
        }
        out.h_pts = static_cast<int>(hx.size());
        if (static_cast<int>(hx.size()) < p_.min_h_pts) { out.reject = kHPts; return out; }
        out.h_span = hx.back() - hx.front();
        if (out.h_span < static_cast<double>(p_.min_h_span)) {
            out.reject = kHSpan;
            return out;
        }

        double m1 = 0.0, b1 = 0.0;   // 上边缘: y = m1*x + b1
        double m2 = 0.0, b2 = 0.0;   // 右边缘: x = m2*y + b2
        if (!detail::fit_line(hx, hy, m1, b1)) { out.reject = kFit; return out; }
        if (!detail::fit_line(vy, vx, m2, b2)) { out.reject = kFit; return out; }

        const double top_tilt = detail::deg(std::atan(m1));
        const double right_tilt = detail::deg(std::atan(m2));
        out.top_tilt_deg = top_tilt;
        out.right_tilt_deg = right_tilt;
        if (std::fabs(top_tilt) > p_.max_tilt_deg) { out.reject = kTilt; return out; }
        if (std::fabs(right_tilt) > p_.max_tilt_deg) { out.reject = kTilt; return out; }

        // ---- 5) 交点 ----
        const double den = 1.0 - m1 * m2;
        if (std::fabs(den) < 0.05) { out.reject = kXsec; return out; }
        const double cx = (m2 * b1 + b2) / den;
        const double cy = m1 * cx + b1;
        if (cx < 0.0 || cx >= static_cast<double>(xh)) { out.reject = kXsec; return out; }
        if (cy < y_top - p_.corner_y_tol || cy > y_top + p_.corner_y_tol) {
            out.reject = kXsec;
            return out;
        }

        // 折角 = 右边缘走向(下) − 上边缘走向(右)
        const double a_top = std::atan2(m1, 1.0);
        const double a_right = std::atan2(1.0, m2);
        double turn = detail::deg(a_right - a_top);
        while (turn <= -180.0) turn += 360.0;
        while (turn > 180.0) turn -= 360.0;

        out.valid = true;
        out.reject = kOk;
        out.x = cx;
        out.y = cy;
        out.bend_deg = std::fabs(turn);
        return out;
    }

    Params p_;
    int hits_ = 0;
    int misses_ = 0;
    bool have_ = false;
    Corner last_;
};

}  // namespace left_corner
