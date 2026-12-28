// snapshot.hpp — 每帧快照（上位机 /state 的数据源）
//
// 原来是 21 个平铺参数的 publish_frame_snapshot(...)：其中
// (bool, int, int, int) 近端一组、远端一组，类型完全一样、位置相邻，
// 传反了编译器不会报错，现场表现是"方向乱打"。这里收成 Input：
// 近端/远端各是一个 PickPoint，调用方按字段名填，填错位置这种事不再可能。
//
// 指针成员全部指向主循环栈上的对象，调用方填好再传进来（同一个线程，同一帧内有效）。
#pragma once

#include <opencv2/core.hpp>

#include <vector>

#include "platform/frame_report.hpp"
#include "platform/gcs_control.hpp"
#include "modules/steer_control.hpp"
#include "modules/turn_class.hpp"
#include "vision/track_edges.hpp"
#include "vision/yellow_line_detect.hpp"

namespace snapshot {

struct Input {
    int frame_count = 0;
    double fps = 0.0;
    const trackmsg::TrackEdges* edges = nullptr;
    // center_route 的 y 递减（近 → 远），与 edges->center 的方向相反，别混用
    const std::vector<cv::Point>* center_route = nullptr;
    int roi_top_effective = 0;
    trackmsg::PickPoint near;
    trackmsg::PickPoint far;
    const yellow_line::Result* measured_yellow = nullptr;
    double yellow_confidence = 0.0;
    int stop_phase = 0;
    // 黄线停车状态机诊断（/state.yellow）：面板上"阈值/丢帧/冷却"调完能立刻看到对策量
    bool yellow_armed = false;
    int yellow_lost = 0;
    int yellow_lost_target = 0;
    int yellow_events = 0;
    int yellow_cooldown = 0;
    // 上一次触发原因：0=还没停过 1=触发行触发 2=完全丢失兜底触发
    int yellow_reason = 0;
    int frame_cols = 0;
    int frame_rows = 0;
    const trackmsg::FrameTiming* timing = nullptr;
    const trackmsg::SteerTerms* steer = nullptr;
    const trackmsg::DigitReport* digits = nullptr;
    // 红区避让（modules/red_avoid.hpp）。没有红区时也要传：HOLD 期间有效
    const trackmsg::RedReport* red = nullptr;
    // 环岛 / 岔道地图状态机（modules/roundabout.hpp）
    const roundabout::Output* roundabout_state = nullptr;
    // 转弯类型识别（modules/turn_class.hpp）：turn 是本帧状态，turn_last 是上一段结算结果
    const trackmsg::TurnClassState* turn = nullptr;
    const trackmsg::TurnClasser::Segment* turn_last = nullptr;
    // 盲右弯兜底（modules/blind_right_turn.hpp，2026-12-01）
    int blind_stage = 0;
    int blind_overridden = 0;
    int blind_far_x = 0;
    int blind_far_y = 0;
    double blind_top_dist = 0.0;
};

void publish(const Input& in);

}   // namespace snapshot