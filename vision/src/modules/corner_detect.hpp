// corner_detect.hpp —— 边线拐点检测（v1 重写，2026-11-27）
//
// 输入：逐行边线点列（y 递增，正常情况下一行一个点），左右各一条。
// 输出：单侧最多一个拐点，含转角、两侧支撑长度、模型与诊断量。
//
// 处理流程（单侧单帧）：
//   1) 按行切段：相邻两点 y 不连续（Δy != 1）即视为断口，分段处理；
//      每段首尾各剔除 end_margin_rows 行，那里贴着 ROI/遮罩边界，拟合不可信。
//   2) 滑窗拟合：窗长 W ∈ {win_near, win_mid, win_far}，步长 stride。
//      x = a + b·(y − yc) 最小二乘；maxerr 超限且点数够时删掉残差最大的一点
//      重拟合（最多 2 轮）；直线实在拟合不了（长弧线）再试二次
//      x = a + b·u + c·u²（|c| 钳上限，防止把噪声当曲率）。
//   3) 候选：同一段内取 lag_short / lag_long 两种基线的窗对 (i, i+lag)，
//      Δθ = θ_j − θ_i。两侧窗都必须是直线模型、同号、|Δθ| ≥ turn_min，
//      且通过拟合噪声的显著性门限 |Δθ| ≥ k·(σi+σj)/2。
//      lag_short 抓尖锐拐角（2 行内角度已转开），lag_long 抓圆角/缓弯
//      （12~20 行才转完 30°，2 行基线的 Δθ 只有 5°，必须靠长基线）。
//      两窗直线求交得到拐点位置，交点必须落在两窗中心 ±W/2 内，否则丢弃。
//   4) 突起对过滤：反号且间距 < bump_len 的两个候选（V 形回折）双双丢弃；
//      同号且间距 < bump_len、且中间边线偏离两角连线 > bump_dev 的也双双丢弃
//      ——后者专治「小三角形突起」：两个基角同号、间距 16px，中间却凸出 32px。
//   5) 支撑验证：从交点向两侧各跳过 W/2 行（避开断点附近的圆角污染），
//      逐行生长、每长一行重新拟合；直线失败退二次（弧线）。
//      每一步做折角自检：支撑前半段与后半段切线差 > kink_max 就停，
//      防止支撑一口气吞下第二个拐角。支撑要满足最小弧长、最少行数、内点比例。
//   6) 多尺度投票：三个尺度各自给出最佳候选，按位置/转角聚类，
//      票数 ≥ min_scale_votes 才输出；转角取簇中位数，位置取最大窗那个。
//   7) 帧间确认：Tracker 做「候选 / 确认 / 保持 / 失效」状态机。
//      普通档 confirm=2 hold=2，最终停车档 confirm=3 hold=0，由调用方配置。
//
// 约定（与旧版 /state、overlay 保持一致）：
//   * tangent_deg 是近端（靠近机器人一侧）的出射方向角，0° = 沿 +y 竖直向下，
//     正值表示边线随 y 增大而向 +x 倾斜；
//   * turn_deg = 远端切线 − 近端切线。
//
// 本文件不依赖 OpenCV / ROS，纯头文件，可直接单测。

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace corner_detect {

constexpr double kDegree = 180.0 / 3.14159265358979323846;

// 角度归一化到 (-180, 180]
inline double wrap_deg(double deg) {
    while (deg > 180.0) {
        deg -= 360.0;
    }
    while (deg <= -180.0) {
        deg += 360.0;
    }
    return deg;
}

// 检测参数 ---------------------------------------------------------------

struct Config {
    // 滑窗
    int stride = 2;        // 窗口步长（行）
    int win_near = 9;      // 小尺度窗长（行），抓尖锐拐角
    int win_mid = 13;      // 中尺度
    int win_far = 17;      // 大尺度，抓圆角/缓弯，抗噪最好
    int lag_short = 2;     // 短基线（行）
    int lag_long = 8;      // 长基线（行）：12~20 行转完 30° 的圆角靠它

    // 角度判据
    double turn_min_deg = 12.0;   // 最小转角
    double turn_ref_deg = 45.0;   // 评分归一化的参考转角
    double significance_k = 1.0;  // 显著性：|Δθ| ≥ k·(σi+σj)/2；0=关闭门限

    // 拟合门限
    double resid_rms_px = 2.0;  // 拟合 rms 上限
    double resid_max_px = 3.0;  // 拟合最大偏差上限
    int end_margin_rows = 10;   // 段首尾不参与候选的行数

    // 支撑
    double support_min_px = 30.0;       // 单侧最小支撑弧长
    double support_max_rows = 44.0;     // 单侧支撑最多生长行数
    int min_support_rows = 4;           // 单侧支撑最少行数
    double support_min_coverage = 0.6;  // 支撑内点比例下限
    double kink_max_deg = 30.0;         // 支撑内部折角门限（前半/后半切线差）

    // 突起对
    double bump_len_px = 26.0;  // 突起对最大间距
    double bump_dev_px = 6.0;   // 同号对：中间段偏离两角连线的门限

    // 多尺度投票
    int min_scale_votes = 2;      // 最少确认尺度数
    double scale_pos_rows = 4.0;  // 尺度间位置容差（行）
    double scale_turn_deg = 8.0;  // 尺度间转角容差

    // 其它
    double quad_c_limit = 0.05;  // 二次项上限（px / 行²）
};

// 单侧检测结果 -----------------------------------------------------------

struct Corner {
    bool valid = false;
    int x = 0;
    int y = 0;
    double tangent_deg = 0.0;  // 近端出射方向角
    double turn_deg = 0.0;     // 远端 − 近端切线角
    double rms_px = 0.0;       // 两侧窗拟合残差较大者

    // 诊断量（/state 用）
    double left_support_px = 0.0;   // 远端（较小 y）支撑弧长
    double right_support_px = 0.0;  // 近端（较大 y）支撑弧长
    int left_model = 0;             // 0=none 1=line 2=arc
    int right_model = 0;
    double coverage = 0.0;  // 两侧支撑内点比例的较小者
    int scale_votes = 0;    // 通过的尺度数
};

struct Result {
    Corner left;
    Corner right;
};

// 帧间状态 ---------------------------------------------------------------

enum class Status {
    kLost = 0,       // 连续丢失，不再上报
    kCandidate = 1,  // 本帧刚出现，还在累积帧数
    kConfirmed = 2,  // 连续多帧稳定，可用
    kHolding = 3,    // 本帧丢失，但仍在保持窗口内，沿用上一帧结果
};

inline const char* status_name(Status status) {
    switch (status) {
        case Status::kCandidate:
            return "candidate";
        case Status::kConfirmed:
            return "confirmed";
        case Status::kHolding:
            return "holding";
        case Status::kLost:
        default:
            break;
    }
    return "lost";
}

namespace detail {

// 一段连续边线：y 从 y0 开始逐行一个点 ---------------------------------

struct Run {
    int y0 = 0;
    std::vector<double> x;

    int rows() const { return static_cast<int>(x.size()); }
};

// 一次最小二乘拟合结果 ---------------------------------------------------

struct Fit {
    bool valid = false;
    int model = 0;  // 0=none 1=line 2=quad
    int lo = 0;     // 局部行索引（含）
    int hi = 0;
    double yc = 0.0;  // 拟合中心（局部行索引）
    double a = 0.0;   // x = a + b·u + c·u²，u = i − yc
    double b = 0.0;
    double c = 0.0;
    double rms = 0.0;
    double maxerr = 0.0;
    double theta_deg = 0.0;
    int n = 0;
};

// 在局部行索引 at 处的切线角（度）
inline double fit_theta_at(const Fit& f, double at) {
    const double db = f.b + 2.0 * f.c * (at - f.yc);
    return std::atan(db) * kDegree;
}

// 在局部行索引 at 处的 x
inline double fit_x_at(const Fit& f, double at) {
    const double u = at - f.yc;
    return f.a + f.b * u + f.c * u * u;
}

// 3x3 线性方程组（增广矩阵）求解，Cramer 法则
inline bool solve3x3(const double m[3][4], double& x0, double& x1, double& x2) {
    const double det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
                       m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                       m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (std::fabs(det) < 1e-9) {
        return false;
    }
    const double d0 = m[0][3] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
                      m[0][1] * (m[1][3] * m[2][2] - m[1][2] * m[2][3]) +
                      m[0][2] * (m[1][3] * m[2][1] - m[1][1] * m[2][3]);
    const double d1 = m[0][0] * (m[1][3] * m[2][2] - m[1][2] * m[2][3]) -
                      m[0][3] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                      m[0][2] * (m[1][0] * m[2][3] - m[1][3] * m[2][0]);
    const double d2 = m[0][0] * (m[1][1] * m[2][3] - m[1][3] * m[2][1]) -
                      m[0][1] * (m[1][0] * m[2][3] - m[1][3] * m[2][0]) +
                      m[0][3] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    x0 = d0 / det;
    x1 = d1 / det;
    x2 = d2 / det;
    return true;
}

// 直线拟合：x = a + b·u，u 以区间中心为中心化（避免大数相减）。
// excl 为需要跳过的行索引（最多 2 个），可为 nullptr。
inline void fit_line(const Run& run, int lo, int hi, const int* excl, Fit& out) {
    out = Fit{};
    const double yc = 0.5 * (lo + hi);
    double n = 0.0, su = 0.0, suu = 0.0, sx = 0.0, sux = 0.0;
    for (int i = lo; i <= hi; ++i) {
        if (excl != nullptr && (i == excl[0] || i == excl[1])) {
            continue;
        }
        const double u = i - yc;
        const double xv = run.x[static_cast<std::size_t>(i)];
        n += 1.0;
        su += u;
        suu += u * u;
        sx += xv;
        sux += u * xv;
    }
    const double det = n * suu - su * su;
    if (n < 2.0 || std::fabs(det) < 1e-9) {
        return;
    }
    out.b = (n * sux - su * sx) / det;
    out.a = (sx - out.b * su) / n;
    out.c = 0.0;
    out.yc = yc;
    out.lo = lo;
    out.hi = hi;
    out.n = static_cast<int>(n);
    out.model = 1;
    out.valid = true;

    double sse = 0.0;
    double maxerr = 0.0;
    for (int i = lo; i <= hi; ++i) {
        if (excl != nullptr && (i == excl[0] || i == excl[1])) {
            continue;
        }
        const double d = run.x[static_cast<std::size_t>(i)] - (out.a + out.b * (i - yc));
        sse += d * d;
        maxerr = std::max(maxerr, std::fabs(d));
    }
    out.rms = std::sqrt(sse / n);
    out.maxerr = maxerr;
    out.theta_deg = std::atan(out.b) * kDegree;
}

// 二次拟合：x = a + b·u + c·u²（只在直线失败时用）
inline bool fit_quad(const Run& run, int lo, int hi, const int* excl, double c_limit, Fit& out) {
    out = Fit{};
    const double yc = 0.5 * (lo + hi);
    double n = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0;
    double sy = 0.0, s1y = 0.0, s2y = 0.0;
    for (int i = lo; i <= hi; ++i) {
        if (excl != nullptr && (i == excl[0] || i == excl[1])) {
            continue;
        }
        const double u = i - yc;
        const double u2 = u * u;
        const double xv = run.x[static_cast<std::size_t>(i)];
        n += 1.0;
        s1 += u;
        s2 += u2;
        s3 += u2 * u;
        s4 += u2 * u2;
        sy += xv;
        s1y += u * xv;
        s2y += u2 * xv;
    }
    if (n < 4.0) {
        return false;
    }
    const double m[3][4] = {
        {n, s1, s2, sy},
        {s1, s2, s3, s1y},
        {s2, s3, s4, s2y},
    };
    double a = 0.0, b = 0.0, c = 0.0;
    if (!solve3x3(m, a, b, c)) {
        return false;
    }
    if (std::fabs(c) > c_limit) {
        return false;
    }
    double sse = 0.0;
    double maxerr = 0.0;
    for (int i = lo; i <= hi; ++i) {
        if (excl != nullptr && (i == excl[0] || i == excl[1])) {
            continue;
        }
        const double u = i - yc;
        const double d = run.x[static_cast<std::size_t>(i)] - (a + b * u + c * u * u);
        sse += d * d;
        maxerr = std::max(maxerr, std::fabs(d));
    }
    out.a = a;
    out.b = b;
    out.c = c;
    out.yc = yc;
    out.lo = lo;
    out.hi = hi;
    out.n = static_cast<int>(n);
    out.model = 2;
    out.valid = true;
    out.rms = std::sqrt(sse / n);
    out.maxerr = maxerr;
    out.theta_deg = fit_theta_at(out, yc);
    return true;
}

// 稳健窗口拟合：直线 → 迭代剔 1~2 个最大残差点 → 仍不行且窗够长则退二次
inline Fit fit_window(const Run& run, int lo, int hi, const Config& cfg) {
    int excl[2] = {-1, -1};
    int nexcl = 0;
    Fit line;
    for (;;) {
        fit_line(run, lo, hi, excl, line);
        if (!line.valid) {
            return Fit{};
        }
        if (line.maxerr <= cfg.resid_max_px || line.n < 7 || nexcl >= 2) {
            break;
        }
        double worst = -1.0;
        int worst_index = -1;
        for (int i = lo; i <= hi; ++i) {
            if (i == excl[0] || i == excl[1]) {
                continue;
            }
            const double d = std::fabs(run.x[static_cast<std::size_t>(i)] -
                                       (line.a + line.b * (i - line.yc)));
            if (d > worst) {
                worst = d;
                worst_index = i;
            }
        }
        if (worst_index < 0) {
            break;
        }
        excl[nexcl++] = worst_index;
    }
    if (line.valid && line.rms <= cfg.resid_rms_px && line.maxerr <= cfg.resid_max_px) {
        return line;
    }
    if (hi - lo + 1 >= 11) {
        Fit quad;
        if (fit_quad(run, lo, hi, excl, cfg.quad_c_limit, quad) &&
            quad.rms <= cfg.resid_rms_px && quad.maxerr <= cfg.resid_max_px) {
            return quad;
        }
    }
    return Fit{};
}

// 单侧支撑 ---------------------------------------------------------------

struct Support {
    bool valid = false;
    int model = 0;
    int lo = 0;  // 覆盖的局部行索引
    int hi = 0;
    int rows = 0;
    double length_px = 0.0;
    double coverage = 0.0;
    double rms = 0.0;
    double maxerr = 0.0;
    double tangent_deg = 0.0;  // 靠近断点那一端的切线
};

// 支撑的一段区间能不能接受：直线优先，失败退二次；再查内部折角
inline bool support_accept(const Run& run, int lo, int hi, const Config& cfg, Fit& out) {
    Fit line;
    fit_line(run, lo, hi, nullptr, line);
    if (line.valid && line.rms <= cfg.resid_rms_px && line.maxerr <= cfg.resid_max_px) {
        out = line;
    } else {
        Fit quad;
        if (!fit_quad(run, lo, hi, nullptr, cfg.quad_c_limit, quad) ||
            quad.rms > cfg.resid_rms_px * 1.3) {
            return false;
        }
        out = quad;
    }
    // 支撑内部不能藏着第二个拐角
    const int count = hi - lo + 1;
    if (count >= 8) {
        const int mid = (lo + hi) / 2;
        Fit head;
        Fit tail;
        fit_line(run, lo, mid, nullptr, head);
        fit_line(run, mid, hi, nullptr, tail);
        if (head.valid && tail.valid &&
            std::fabs(wrap_deg(tail.theta_deg - head.theta_deg)) > cfg.kink_max_deg) {
            return false;
        }
    }
    return true;
}

// 支撑生长：从 split 出发，跳过 skip 行后向 dir 方向逐行延伸
inline Support grow_support(const Run& run, int split, int dir, int skip, const Config& cfg) {
    Support support;
    const int rows = run.rows();
    int start = split + dir * skip;
    if (start < 0 || start >= rows) {
        return support;
    }

    // 起点可能还压在残留圆角上：最多往后挪 2 行再试
    int end = start;
    bool started = false;
    for (int shift = 0; shift < 3 && !started; ++shift) {
        const int s = start + dir * shift;
        const int n = s + dir;
        if (s < 0 || s >= rows || n < 0 || n >= rows) {
            break;
        }
        Fit fit;
        if (support_accept(run, std::min(s, n), std::max(s, n), cfg, fit)) {
            start = s;
            end = n;
            started = true;
        }
    }
    if (!started) {
        return support;
    }

    for (int step = 0; step < static_cast<int>(cfg.support_max_rows); ++step) {
        const int next = end + dir;
        if (next < 0 || next >= rows) {
            break;
        }
        Fit fit;
        if (!support_accept(run, std::min(start, next), std::max(start, next), cfg, fit)) {
            break;
        }
        end = next;
    }

    const int lo = std::min(start, end);
    const int hi = std::max(start, end);
    Fit fit;
    if (!support_accept(run, lo, hi, cfg, fit)) {
        return support;
    }

    double length = 0.0;
    int inliers = 0;
    int points = 0;
    const double tol = std::max(0.8, 2.0 * cfg.resid_rms_px);
    for (int i = lo; i <= hi; ++i) {
        const double xv = run.x[static_cast<std::size_t>(i)];
        if (std::fabs(xv - fit_x_at(fit, i)) <= tol) {
            ++inliers;
        }
        ++points;
        if (i > lo) {
            const double dx = xv - run.x[static_cast<std::size_t>(i - 1)];
            length += std::sqrt(dx * dx + 1.0);
        }
    }
    if (points <= 0) {
        return support;
    }

    support.valid = length >= cfg.support_min_px && points >= cfg.min_support_rows;
    support.model = fit.model;
    support.lo = lo;
    support.hi = hi;
    support.rows = points;
    support.length_px = length;
    support.coverage = static_cast<double>(inliers) / static_cast<double>(points);
    support.rms = fit.rms;
    support.maxerr = fit.maxerr;
    // 靠近断点的一端：dir < 0 是远端支撑，断点在 hi 一侧
    support.tangent_deg = fit_theta_at(fit, dir < 0 ? hi : lo);
    if (support.coverage < cfg.support_min_coverage) {
        support.valid = false;
    }
    return support;
}

// 候选 -------------------------------------------------------------------

struct Candidate {
    bool valid = false;
    double y = 0.0;    // 绝对行坐标
    double x = 0.0;
    double idx = 0.0;  // 局部行索引
    double turn_deg = 0.0;
    double theta_near = 0.0;
    double theta_far = 0.0;
    double rms = 0.0;
    double score = 0.0;
    Support far_support;
    Support near_support;
};

// 拟合噪声对应的切线角标准差（度）
inline double fit_sigma_deg(const Fit& f) {
    if (!f.valid || f.n < 3) {
        return 90.0;
    }
    const double n = static_cast<double>(f.n);
    const double suu = n * (n * n - 1.0) / 12.0;
    if (suu <= 0.0) {
        return 90.0;
    }
    return std::atan(f.rms / std::sqrt(suu)) * kDegree;
}

// 中间段相对两角连线的最大偏离（px）
inline double bump_deviation(const Run& run, const Candidate& a, const Candidate& b) {
    const double ya = std::min(a.y, b.y);
    const double yb = std::max(a.y, b.y);
    const double xa = (a.y <= b.y) ? a.x : b.x;
    const double xb = (a.y <= b.y) ? b.x : a.x;
    if (yb - ya < 1.0) {
        return 0.0;
    }
    double dev = 0.0;
    for (int row = static_cast<int>(std::ceil(ya)); row <= static_cast<int>(std::floor(yb)); ++row) {
        const int idx = row - run.y0;
        if (idx < 0 || idx >= run.rows()) {
            continue;
        }
        const double t = (row - ya) / (yb - ya);
        const double chord = xa + (xb - xa) * t;
        dev = std::max(dev, std::fabs(run.x[static_cast<std::size_t>(idx)] - chord));
    }
    return dev;
}

// 一段边线、一个尺度：候选 -> 去重 -> 突起对 -> 支撑 -> 评分最佳
inline Candidate best_candidate(const Run& run, int win, const Config& cfg) {
    Candidate best;
    const int margin = cfg.end_margin_rows;
    const int rows = run.rows();
    if (rows < 2 * margin + win) {
        return best;
    }

    std::vector<Candidate> candidates;
    const int lags[2] = {cfg.lag_short, cfg.lag_long};
    for (int lag_index = 0; lag_index < 2; ++lag_index) {
        const int lag = lags[lag_index];
        if (lag < 1) {
            continue;
        }
        for (int i = margin; i + win - 1 + lag + win - 1 <= rows - margin; i += cfg.stride) {
            const int j = i + lag;
            const Fit far_fit = fit_window(run, i, i + win - 1, cfg);
            if (!far_fit.valid || far_fit.model != 1) {
                continue;
            }
            const Fit near_fit = fit_window(run, j, j + win - 1, cfg);
            if (!near_fit.valid || near_fit.model != 1) {
                continue;
            }
            const double theta_far = far_fit.theta_deg;
            const double theta_near = near_fit.theta_deg;
            if (theta_far * theta_near < 0.0) {
                continue;  // 异号 = V 形回折，不认
            }
            const double dtheta = theta_near - theta_far;
            if (std::fabs(dtheta) < cfg.turn_min_deg) {
                continue;
            }
            const double sigma = 0.5 * (fit_sigma_deg(far_fit) + fit_sigma_deg(near_fit));
            if (std::fabs(dtheta) < cfg.significance_k * sigma) {
                continue;
            }

            // 两窗直线求交（统一到绝对行坐标）
            const double abs_far = far_fit.a - far_fit.b * (run.y0 + far_fit.yc);
            const double abs_near = near_fit.a - near_fit.b * (run.y0 + near_fit.yc);
            const double den = far_fit.b - near_fit.b;
            if (std::fabs(den) < 0.05) {
                continue;
            }
            const double y_cross = (abs_near - abs_far) / den;
            const double y_far_center = run.y0 + far_fit.yc;
            const double y_near_center = run.y0 + near_fit.yc;
            const double lo_y =
                std::min(y_far_center, y_near_center) - 0.5 * static_cast<double>(win);
            const double hi_y =
                std::max(y_far_center, y_near_center) + 0.5 * static_cast<double>(win);
            if (y_cross < lo_y || y_cross > hi_y) {
                continue;
            }

            Candidate cand;
            cand.valid = true;
            cand.y = y_cross;
            cand.x = abs_far + far_fit.b * y_cross;
            cand.idx = y_cross - run.y0;
            cand.theta_far = theta_far;
            cand.theta_near = theta_near;
            cand.turn_deg = theta_far - theta_near;
            cand.rms = std::max(far_fit.rms, near_fit.rms);
            candidates.push_back(cand);
        }
    }
    if (candidates.empty()) {
        return best;
    }

    // 同一尺度下邻近窗口会重复报同一个角：去重，保留 |turn| 大的
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) {
                  return std::fabs(a.turn_deg) > std::fabs(b.turn_deg);
              });
    std::vector<Candidate> unique;
    const double sep = std::max(3.0, static_cast<double>(win) / 3.0);
    for (const Candidate& cand : candidates) {
        bool dup = false;
        for (const Candidate& kept : unique) {
            if (std::fabs(cand.y - kept.y) < sep) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            unique.push_back(cand);
        }
    }

    // 突起对过滤
    std::vector<bool> drop(unique.size(), false);
    for (std::size_t i = 0; i < unique.size(); ++i) {
        for (std::size_t j = i + 1; j < unique.size(); ++j) {
            const double dy = unique[j].y - unique[i].y;
            const double dx = unique[j].x - unique[i].x;
            if (std::sqrt(dx * dx + dy * dy) > cfg.bump_len_px) {
                continue;
            }
            const bool opposite = (unique[i].turn_deg >= 0.0) != (unique[j].turn_deg >= 0.0);
            if (opposite) {
                drop[i] = true;
                drop[j] = true;
                continue;
            }
            if (bump_deviation(run, unique[i], unique[j]) > cfg.bump_dev_px) {
                drop[i] = true;
                drop[j] = true;
            }
        }
    }

    // 支撑验证 + 评分
    for (std::size_t i = 0; i < unique.size(); ++i) {
        if (drop[i]) {
            continue;
        }
        Candidate& cand = unique[i];
        const int split = static_cast<int>(std::lround(cand.idx));
        const int skip = std::max(2, win / 2);
        cand.far_support = grow_support(run, split, -1, skip, cfg);
        cand.near_support = grow_support(run, split, +1, skip, cfg);
        if (!cand.far_support.valid || !cand.near_support.valid) {
            continue;
        }
        // 真实转角用两侧支撑在交界处的切线算：窗对角度差只反映 lag 内的局部变化，
        // 圆角会被窗口平均掉（12 行转 30° 时窗对只有 20°），不能当转角上报。
        cand.turn_deg =
            wrap_deg(cand.far_support.tangent_deg - cand.near_support.tangent_deg);
        if (std::fabs(cand.turn_deg) < cfg.turn_min_deg) {
            continue;
        }
        const double turn_norm =
            std::min(1.0, std::fabs(cand.turn_deg) / std::max(1.0, cfg.turn_ref_deg));
        const double sup_norm =
            0.5 * (std::min(1.0, cand.far_support.length_px / (2.0 * cfg.support_min_px)) +
                   std::min(1.0, cand.near_support.length_px / (2.0 * cfg.support_min_px)));
        const double stab = 1.0 - std::min(1.0, cand.rms / std::max(0.1, cfg.resid_max_px));
        cand.score = 0.45 * sup_norm + 0.35 * turn_norm + 0.20 * stab;
        if (!best.valid || cand.score > best.score) {
            best = cand;
        }
    }
    return best;
}

inline Corner to_corner(const Candidate& cand, int votes) {
    Corner corner;
    if (!cand.valid) {
        return corner;
    }
    corner.valid = true;
    corner.x = static_cast<int>(std::lround(cand.x));
    corner.y = static_cast<int>(std::lround(cand.y));
    corner.tangent_deg = cand.theta_near;
    corner.turn_deg = wrap_deg(cand.turn_deg);
    corner.rms_px = cand.rms;
    corner.left_support_px = cand.far_support.length_px;
    corner.right_support_px = cand.near_support.length_px;
    corner.left_model = cand.far_support.model;
    corner.right_model = cand.near_support.model;
    corner.coverage = std::min(cand.far_support.coverage, cand.near_support.coverage);
    corner.scale_votes = votes;
    return corner;
}

}  // namespace detail

// 单侧检测 ---------------------------------------------------------------

template <typename PointT>
Corner detect_side(const std::vector<PointT>& points, const Config& cfg = Config{}) {
    Corner none;
    if (points.size() < 8) {
        return none;
    }

    // 切段：相邻两点 y 不连续即断开
    std::vector<detail::Run> runs;
    {
        detail::Run run;
        bool open = false;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const int y = static_cast<int>(points[i].y);
            const double x = static_cast<double>(points[i].x);
            if (!open) {
                run = detail::Run{};
                run.y0 = y;
                run.x.push_back(x);
                open = true;
                continue;
            }
            const int prev_y = run.y0 + run.rows() - 1;
            if (y == prev_y + 1) {
                run.x.push_back(x);
            } else {
                runs.push_back(run);
                run = detail::Run{};
                run.y0 = y;
                run.x.push_back(x);
            }
        }
        if (!run.x.empty()) {
            runs.push_back(run);
        }
    }

    // 每个尺度各自出最佳候选
    struct ScalePick {
        int run_index = 0;
        int win = 0;
        detail::Candidate cand;
    };
    std::vector<ScalePick> picks;
    const int wins[3] = {cfg.win_near, cfg.win_mid, cfg.win_far};
    for (std::size_t r = 0; r < runs.size(); ++r) {
        for (int w = 0; w < 3; ++w) {
            const detail::Candidate cand = detail::best_candidate(runs[r], wins[w], cfg);
            if (!cand.valid) {
                continue;
            }
            ScalePick pick;
            pick.run_index = static_cast<int>(r);
            pick.win = wins[w];
            pick.cand = cand;
            picks.push_back(pick);
        }
    }
    if (picks.empty()) {
        return none;
    }

    // 多尺度投票：按位置/转角聚类，取票数最多（同票取窗最大）的簇
    int best_votes = 0;
    int best_win = 0;
    int best_index = -1;
    std::vector<bool> used(picks.size(), false);
    for (std::size_t i = 0; i < picks.size(); ++i) {
        if (used[i]) {
            continue;
        }
        int votes = 0;
        int top_win = 0;
        int top_index = static_cast<int>(i);
        for (std::size_t j = i; j < picks.size(); ++j) {
            if (used[j] || picks[j].run_index != picks[i].run_index) {
                continue;
            }
            if (std::fabs(picks[j].cand.y - picks[i].cand.y) > cfg.scale_pos_rows) {
                continue;
            }
            if (std::fabs(wrap_deg(picks[j].cand.turn_deg - picks[i].cand.turn_deg)) >
                cfg.scale_turn_deg) {
                continue;
            }
            used[j] = true;
            ++votes;
            if (picks[j].win > top_win) {
                top_win = picks[j].win;
                top_index = static_cast<int>(j);
            }
        }
        if (votes > best_votes || (votes == best_votes && top_win > best_win)) {
            best_votes = votes;
            best_win = top_win;
            best_index = top_index;
        }
    }
    if (best_index < 0 || best_votes < cfg.min_scale_votes) {
        return none;
    }

    detail::Candidate winner = picks[static_cast<std::size_t>(best_index)].cand;
    const int winner_run = picks[static_cast<std::size_t>(best_index)].run_index;

    // 转角取同簇各尺度的中位数（位置仍用最大窗的交点）
    std::vector<double> turns;
    turns.reserve(3);
    for (std::size_t j = 0; j < picks.size(); ++j) {
        if (picks[j].run_index != winner_run) {
            continue;
        }
        if (std::fabs(picks[j].cand.y - winner.y) <= cfg.scale_pos_rows &&
            std::fabs(wrap_deg(picks[j].cand.turn_deg - winner.turn_deg)) <= cfg.scale_turn_deg) {
            turns.push_back(picks[j].cand.turn_deg);
        }
    }
    if (!turns.empty()) {
        std::sort(turns.begin(), turns.end());
        winner.turn_deg = turns[turns.size() / 2];
    }
    return detail::to_corner(winner, best_votes);
}

template <typename PointT>
Result detect(const std::vector<PointT>& left, const std::vector<PointT>& right,
              const Config& cfg = Config{}) {
    Result result;
    result.left = detect_side(left, cfg);
    result.right = detect_side(right, cfg);
    return result;
}

// 帧间状态机 -------------------------------------------------------------

struct TrackConfig {
    int confirm_frames = 2;              // 连续多少帧才 confirmed
    int hold_frames = 2;                 // 丢失后保持多少帧
    double max_jump_px = 24.0;           // 帧间位置跳变上限
    double max_turn_jump_deg = 25.0;     // 帧间转角跳变上限
    double max_support_drop_px = 16.0;   // 帧间支撑允许塌陷量
};

struct TrackOutput {
    Corner corner;
    Status status = Status::kLost;
    int hits = 0;
    int misses = 0;
};

class Tracker {
public:
    void set_config(const TrackConfig& cfg) { cfg_ = cfg; }
    const TrackConfig& config() const { return cfg_; }

    void reset() {
        last_ = Corner{};
        status_ = Status::kLost;
        hits_ = 0;
        misses_ = 0;
        have_last_ = false;
    }

    TrackOutput update(const Corner& input) {
        TrackOutput out;
        if (!input.valid) {
            ++misses_;
            if (have_last_ && last_.valid && cfg_.hold_frames > 0 &&
                misses_ <= cfg_.hold_frames) {
                status_ = Status::kHolding;
                out.corner = last_;
                out.status = status_;
                out.hits = hits_;
                out.misses = misses_;
                return out;
            }
            status_ = Status::kLost;
            hits_ = 0;
            have_last_ = false;
            last_ = Corner{};
            out.status = status_;
            out.misses = misses_;
            return out;
        }

        if (have_last_ && last_.valid && same_target(last_, input)) {
            ++hits_;
        } else {
            hits_ = 1;
        }
        misses_ = 0;
        last_ = input;
        have_last_ = true;
        hits_ = std::min(hits_, 9999);
        status_ = (hits_ >= std::max(1, cfg_.confirm_frames)) ? Status::kConfirmed
                                                             : Status::kCandidate;
        out.corner = input;
        out.status = status_;
        out.hits = hits_;
        return out;
    }

    Status status() const { return status_; }
    int hits() const { return hits_; }
    int misses() const { return misses_; }
    const Corner& last() const { return last_; }
    bool tracking() const { return have_last_; }

private:
    bool same_target(const Corner& a, const Corner& b) const {
        const double dx = static_cast<double>(a.x - b.x);
        const double dy = static_cast<double>(a.y - b.y);
        if (std::sqrt(dx * dx + dy * dy) > cfg_.max_jump_px) {
            return false;
        }
        if ((a.turn_deg >= 0.0) != (b.turn_deg >= 0.0)) {
            return false;
        }
        if (std::fabs(wrap_deg(a.turn_deg - b.turn_deg)) > cfg_.max_turn_jump_deg) {
            return false;
        }
        if (a.right_support_px < b.right_support_px - cfg_.max_support_drop_px ||
            a.left_support_px < b.left_support_px - cfg_.max_support_drop_px) {
            return false;
        }
        return true;
    }

    TrackConfig cfg_{};
    Corner last_{};
    Status status_ = Status::kLost;
    int hits_ = 0;
    int misses_ = 0;
    bool have_last_ = false;
};

}  // namespace corner_detect
