// frame_report.hpp — 上报/显示用的值类型（overlay 与 snapshot 共用）
//
// 这里放的都是"一帧算完之后往外送的东西"：分段计时、控制取点、数字识别结论。
// 取点做成 PickPoint 而不是 (bool valid, int x, int y, int offset) 四个平铺参数：
// 近端和远端类型完全一样，平铺时传反了编译器一声不响，现场表现是"方向乱打"。
#pragma once

#include <array>
#include <vector>

namespace trackmsg {

// 分段计时：板子上没有 perf/gdb，想知道"CPU 花在哪一段"只能自己量。
// 每个数都是本帧实测（ms），/state 的 ms 里直接看得到。
struct FrameTiming {
    double mask = 0.0;
    double center = 0.0;
    double ipm = 0.0;
    double yel = 0.0;
    double draw = 0.0;
    double enc = 0.0;
    double corner = 0.0;   // 拐点检测（普通档 + 严格档，纯 CPU）
    // 掩码流水线拆解（和 mask 同源，只是更细）
    double mask_colour = 0.0;
    double mask_otsu = 0.0;
    double mask_cc = 0.0;
    double mask_hole = 0.0;
};

// 控制真正用的一个取点（近端 / 前视各一个）。
// y 是"实际取到的那一行"，不一定等于请求的行——中线提前出画时会退到更近的一行。
struct PickPoint {
    bool valid = false;
    int x = 0;
    int y = 0;
    int offset_px = 0;   // 相对画面中轴的横向偏移（右为正）
};

// 数字识别 + 大小决策的上报数据（只给 /state 用，上位机拿它画表）
struct DigitReport {
    std::vector<std::array<int, 5>> items;   // {数字, 置信度%, 已判定, x, y}
    int target_digit = 0;
    int target_x = 0;
    int target_y = 0;
    int target_state = 0;   // 0=无 1=跟随 2=保持
    int clamped = 0;
    int shift = 0;
    double alpha = 0.0;
    int obs_age_ms = 0;
};

// 红区避让（modules/red_avoid.hpp，v4.0：自由侧单边 + 走廊）的上报数据：/state.red 与 8080 的避让标记
struct RedReport {
    int valid = 0;      // 1 = 本帧真的命中触发条件（红区框底行过触发行且横向在车道内）
    int side = 0;       // 自由侧单边：-1 = 用左边线、+1 = 用右边线、0 = 不用单边
    int state = 0;      // 0=IDLE 1=AVOID(单边避让) 2=RELEASE(虚宽渐出回正)
    int hold = 0;       // AVOID 剩余帧数（24 帧≈800ms 窗口倒数；其它状态为 0）
    int corridor = 0;   // 本帧生效的走廊宽（px，0 = 不覆盖车道宽模型；半宽 = corridor/2）
    int gap = 0;        // 触发时自由侧剩余缝宽（px，调试用）
    int clamped = 0;    // 1 = 自由侧缝容不下整车（只标记，仍按缝中心走）
    int row = -1;       // 红区框底行（俯视图/画面行）
    // v2.14：红区框底行（**原图**坐标，= 触发判据 red_avoid_trigger_row_raw 比的那一条）
    int row_raw = -1;
    std::array<int, 4> box{{0, 0, 0, 0}};   // 红区框（俯视图坐标 x, y, w, h）
    // 上位机只显示"过了面积闸门"的红区，所以把个数与面积一起报上去。
    //   count = 本帧 hsv_targets 判为 kRedZone 且通过 red_size_ok 的个数（含在车道外、不会被避让的）
    //   area  = 本帧**选中的那个**红区的外接框面积（像素²），没选中为 0
    int count = 0;
    int area = 0;
    // 1 = 避让参与控制；0 = 只报不控（red_avoid_enable=0）。
    // 上位机据此显示"只报不控"，避免把"没动"误读成"判定不用躲"。
    int enabled = 0;
};

}   // namespace trackmsg