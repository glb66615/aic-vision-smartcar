#pragma once
// red_edges.hpp — 红区"上边缘/下边缘两条边"怎么用（纯逻辑，不依赖 OpenCV/ROS，可本机单测）
//
// 2026-11-26 现场定的方案 A。背景（都是板端实测数字）：
//
//   · 红区是**长矩形**，在俯视图里跨很多行。检测框在逆透视前是轴对齐的，
//     所以它的"下边缘（近端）"和"上边缘（远端）"是两个可以分别投影的量。
//   · 下边缘（近端）：红区贴到画面最下沿时它会被画幅裁掉，又落在 IPM 标定四边形
//     下面，直接投过去 row 能到 287（画幅只有 240）—— 只能先夹到标定线再投。
//     夹完 row≈239、横向被压窄（实测 116px 源宽 → 87px 俯视宽），是**外推值**。
//   · 上边缘（远端）：一般正好落在标定区里面，是**真实测量**，横向更宽
//     （同帧实测 −2.2~125.2）。但它那一行的中线已经跑到右边（row≈160 处 cx≈172），
//     单用它算 required=(125+18+26)−172=−3 → 判成"够远" → 完全不避让。
//
//   ⇒ **行号取近端**（谁先撞上谁说了算），**横向取两端的并集**（长矩形，按宽的算更安全）；
//     近端不可用时按现场约定退化到远端（"下偏差点没有了就用上偏差点"）。
//
// 还有一个物理事实：画面下边缘**不是车头**，实测车头到下边缘还有约 30cm 盲区地面。
// 所以 row 压到 239 并不代表"已经压上去了"，此时仍必须继续避让
// （这也是 RedAvoidConfig::row_hi 从 230 改成 239 的原因）。

#include <algorithm>
#include <cmath>

namespace trackmsg {

// 一条边投影后的结果（俯视图坐标）
struct RedEdge {
    bool ok = false;
    int row = 0;    // 这条边落在俯视图的哪一行
    int x0 = 0;     // 横向占用左端
    int x1 = 0;     // 横向占用右端
};

// 选出来的红区占用：避让与画框都用它
struct RedSpan {
    bool ok = false;
    int row = 0;     // 避让用的行号（近端优先，近端不可用才用远端）
    int x0 = 0;      // 横向占用（两端并集）
    int x1 = 0;
    int y_top = 0;   // 画框用的上边界行号（远端那一行）
};

// 把一条边投影后的浮点结果做成 RedEdge，顺带做三道合理性检查：
//   1) 必须是有限数、row 落在 [0, rows-1]（不再自己夹：夹出来的横向是外推的，宁可让另一端上）
//   2) 投影后不能退化成一个点（宽 < 4px）
//   3) 不能宽到横贯画面（> max_span）：那基本是投歪或误检
inline RedEdge red_make_edge(double row_d, double xa, double xb, int rows, int cols, int max_span)
{
    RedEdge e;
    if (!std::isfinite(row_d) || !std::isfinite(xa) || !std::isfinite(xb)) return e;
    if (row_d < 0.0 || row_d > static_cast<double>(rows - 1)) return e;
    const int xl = std::clamp(static_cast<int>(std::lround(std::min(xa, xb))), 0, cols - 1);
    const int xr = std::clamp(static_cast<int>(std::lround(std::max(xa, xb))), 0, cols - 1);
    if (xr - xl < 4) return e;
    if (xr - xl > max_span) return e;
    e.ok = true;
    e.row = static_cast<int>(std::lround(row_d));
    e.x0 = xl;
    e.x1 = xr;
    return e;
}

// 两条边合成一个占用区间：行号取近端，横向取并集，并集过宽就退回近端。
inline RedSpan red_pick_span(const RedEdge& near_e, const RedEdge& far_e, int max_span)
{
    RedSpan s;
    if (!near_e.ok && !far_e.ok) return s;   // 两端都不可信才真的丢
    s.ok = true;
    s.row = near_e.ok ? near_e.row : far_e.row;

    if (near_e.ok && far_e.ok) {
        const int uxl = std::min(near_e.x0, far_e.x0);
        const int uxr = std::max(near_e.x1, far_e.x1);
        if (uxr - uxl <= max_span) {
            s.x0 = uxl;
            s.x1 = uxr;
        } else {
            // 保护：并集宽到不像一个红区了，只信近端，别让它把方向打满
            s.x0 = near_e.x0;
            s.x1 = near_e.x1;
        }
    } else if (near_e.ok) {
        s.x0 = near_e.x0;
        s.x1 = near_e.x1;
    } else {
        s.x0 = far_e.x0;
        s.x1 = far_e.x1;
    }
    // 画框上边界：远端可用就用远端那一行（框就有厚度了），否则给个最小可见高度
    s.y_top = far_e.ok ? std::min(far_e.row, s.row) : s.row;
    if (s.row - s.y_top < 2) s.y_top = std::max(0, s.row - 2);
    return s;
}

}  // namespace trackmsg
