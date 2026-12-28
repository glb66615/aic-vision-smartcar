// 黄线停车状态机：稳定识别黄线 -> 两种方式请求停车（只触发一次，触发即复位+冷却）。
// 2026-11-29 口径：
//   · **不等下位机 0x12 回执**：触发那一帧就复位并进冷却；串口桥收到 0x02 请求后
//     固定连发 5 帧（每 30ms 一帧），发完立刻恢复偏差帧；
//   · **触发行（主判据）**：武装后，真检测帧里黄框底边(原图行) >= yellow_stop_y(默认225)
//     就直接请求停车。等"完全丢失"等于等线出了画面底边，物理上已经压到车头下，再加上
//     检测节拍和刹车距离，现场就是压线；yellow_stop_y=0 表示不用触发行（只靠丢失兜底）；
//   · **完全丢失（兜底）**：丢失计数只认真实跑了检测的帧（隔帧检测，中间帧沿用上次结果
//     不计数），且中间只要再看到黄线就把计数清零——遮挡/线太靠下检测不到时仍能停；
//   · **同一条线只停一次**：触发后锁住武装，要等黄线完全离开视野（真实检测帧看不到）
//     才允许重新武装，避免停在线上时每 2s 重复发 0x02、以及发车瞬间被同一条线再拦一次；
//   · 冷却 60 帧 ≈ 2s（30fps），冷却期内不再武装。
// 所有阈值仍走 gcs::tuning 在线参数；本类只在视觉主循环单线程内使用，不加锁。
#pragma once

#include <algorithm>
#include <iostream>
#include <iomanip>

#include "platform/gcs_control.hpp"
#include "vision/yellow_line_detect.hpp"

class YellowStopDetector {
public:
    enum class Phase { kIdle, kSeen };

    // 喂入本帧黄线实测结果，返回 true 的那一帧主循环应发布 0x02 停车命令（一次性边沿）。
    // detection_fresh = 本帧是否真的跑了黄线检测（false = 隔帧检测的中间帧，沿用上次结果）。
    bool update(const yellow_line::Result& measured, bool detection_fresh = true) {
        // 冷却按视觉帧计数（30fps：60 帧 ≈ 2s），非检测帧也要走，否则会拖成 4s
        if (cooldown_ > 0) {
            --cooldown_;
        }
        // 总开关 yellow_stop_enable=0 时只识别不武装：黄线闪烁也不会发 0x02 停车
        const bool yellow_stop_enabled = gcs::tuning.yellow_stop_enable.load() != 0;
        if (!yellow_stop_enabled) {
            stable_ = false;
            lost_streak_ = 0;
            seen_streak_ = 0;
            phase_ = Phase::kIdle;
            return false;
        }
        // 隔帧检测：中间帧的结果是上一次的缓存，不参与武装/丢失计数——
        // "完全丢失 2 帧"必须是 2 个**真实检测**都看不到黄线（≈133ms @15Hz 检测）。
        if (!detection_fresh) {
            return false;
        }

        // 同一条线只停一次：触发后要等黄线**完全离开视野**（真实检测帧看不到）才允许重新武装。
        // 否则停在线上/线还留在画面近端时，冷却一过就会每 2s 再发一次 0x02；
        // 而且下次发车瞬间也可能被这条已经停过的线再拦一下。
        if (!measured.valid) {
            rearm_locked_ = false;
        }

        // 黄线识别置信度低通滤波：检测到=1，未检测到=0
        const double measured_confidence = measured.valid ? 1.0 : 0.0;
        const double conf_alpha = gcs::tuning.yellow_conf_alpha.load();
        confidence_ = conf_alpha * measured_confidence + (1.0 - conf_alpha) * confidence_;

        // 稳定识别判定：按"已经停过几次"选择阈值（两档都可在线调）
        const int early_event_count = gcs::tuning.yellow_early_count.load();
        const double active_conf_high = (event_index_ < early_event_count)
            ? gcs::tuning.yellow_high_early.load() : gcs::tuning.yellow_high_late.load();
        const int active_lost_to_stop = (event_index_ < early_event_count)
            ? gcs::tuning.yellow_lost_early.load() : gcs::tuning.yellow_lost_late.load();
        // 只有"黄带本体进到近端"才算停车线：半路看到的黄胶带（远、小）不参与武装
        const bool yellow_in_near_zone = measured.valid &&
            (measured.box.y + measured.box.height) >= gcs::tuning.yellow_near_y.load();
        if (yellow_in_near_zone && confidence_ >= active_conf_high) {
            ++seen_streak_;
        } else {
            seen_streak_ = 0;
        }
        // 武装条件：冷却结束 + 同一条线已经离开过视野 + 近端连续 N 帧稳定，避免一帧闪黄就进入待停
        if (cooldown_ == 0 && !rearm_locked_ &&
            seen_streak_ >= gcs::tuning.yellow_arm_frames.load()) {
            stable_ = true;
        }
        if (stable_) {
            // 完全丢失口径：看到一帧就清零重新计数，不再"看到一帧只减 1"
            if (measured.valid) {
                lost_streak_ = 0;
            } else {
                ++lost_streak_;
            }
        }

        // ---- 触发行（主判据，2026-11-29）：武装后黄框底边到了这一行就直接停 ----
        // 为什么不等"完全丢失"：等丢失 = 等线出了画面底边，物理上已经压在车头下，
        // 再叠加检测节拍和刹车距离，现场就是压线。这里只要真检测帧里底边 >= stop_y 就触发；
        // 检测本来就是隔帧跑的（15Hz），再要"连续 N 帧"会把停车点又拖晚约 66ms，
        // 误触发风险由"近端连续 N 帧 + 置信度"的武装条件挡掉。
        // yellow_stop_y = 0 视为关闭触发行（只靠完全丢失兜底）。
        const int stop_row = gcs::tuning.yellow_stop_y.load();
        if (stop_row > 0 && stable_ && measured.valid &&
            (measured.box.y + measured.box.height) >= stop_row) {
            ++event_index_;
            last_reason_ = 1;   // 1 = 触发行触发
            std::cout << "Yellow line reached stop row " << stop_row << " (bottom="
                      << (measured.box.y + measured.box.height)
                      << "); requesting stop (event #" << event_index_ << ")" << std::endl;
            // 不等 0x12：触发当帧立刻复位，并进冷却（黄带还在车头也不马上二次触发）
            rearm_locked_ = true;
            reset_locked();
            cooldown_ = gcs::tuning.yellow_cooldown_frames.load();
            return true;
        }

        if (phase_ == Phase::kIdle) {
            if (stable_) {
                phase_ = Phase::kSeen;
                std::cout << "Yellow line stably detected (conf="
                          << std::fixed << std::setprecision(2) << confidence_
                          << "); armed for stop" << std::endl;
            }
            return false;
        }
        // kSeen：稳定识别后黄线"完全丢失"达到阈值 → 请求停车（兜底路径，只返回一次 true）
        if (lost_streak_ >= active_lost_to_stop) {
            ++event_index_;
            last_reason_ = 2;   // 2 = 完全丢失兜底触发
            std::cout << "Yellow line completely lost " << lost_streak_
                      << " detection frames; requesting stop (event #" << event_index_
                      << ", next uses seen>="
                      << ((event_index_ < early_event_count)
                             ? gcs::tuning.yellow_high_early.load()
                             : gcs::tuning.yellow_high_late.load())
                      << ")" << std::endl;
            // 不等 0x12：触发当帧立刻复位，并进冷却（黄带还在车头也不马上二次触发）
            rearm_locked_ = true;
            reset_locked();
            cooldown_ = gcs::tuning.yellow_cooldown_frames.load();
            return true;
        }
        return false;
    }

    int phase_code() const {
        return phase_ == Phase::kIdle ? 0 : 1;
    }
    double confidence() const { return confidence_; }

    // ---- 只读诊断量：给原图 HUD / /state 用 ----
    // 和面板参数一一对应：arm_frames/置信阈值 -> armed；lost_* -> lost/lost_target；
    // cooldown_frames -> cooldown_left；early_count -> 当前用第几档。
    bool armed() const { return stable_; }
    int lost_streak() const { return lost_streak_; }
    int event_count() const { return event_index_; }
    int cooldown_left() const { return cooldown_; }
    int lost_target() const {
        const int early = gcs::tuning.yellow_early_count.load();
        return (event_index_ < early) ? gcs::tuning.yellow_lost_early.load()
                                      : gcs::tuning.yellow_lost_late.load();
    }
    double conf_target() const {
        const int early = gcs::tuning.yellow_early_count.load();
        return (event_index_ < early) ? gcs::tuning.yellow_high_early.load()
                                      : gcs::tuning.yellow_high_late.load();
    }
    // 黄带底边是否已进近端（"只认近端 y>=yellow_near_y"）——HUD 直接用这个判据
    bool in_near_zone(const yellow_line::Result& measured) const {
        return measured.valid &&
               (measured.box.y + measured.box.height) >= gcs::tuning.yellow_near_y.load();
    }
    // 上一次触发的原因：0=还没停过 1=触发行触发 2=完全丢失兜底触发（HUD/上位机显示用）
    int last_trigger_reason() const { return last_reason_; }

private:
    void reset_locked() {
        phase_ = Phase::kIdle;
        confidence_ = 0.0;
        stable_ = false;
        lost_streak_ = 0;
        seen_streak_ = 0;
        // last_reason_ 不清：现场要能回看"上一次停车是触发行还是丢失兜底"
    }

    int last_reason_ = 0;

    Phase phase_ = Phase::kIdle;
    double confidence_ = 0.0;   // 低通滤波后的黄线置信度(0~1)
    bool stable_ = false;       // 是否已"稳定识别"到黄线(滤波后 conf >= 阈值)
    bool rearm_locked_ = false; // 触发过一条线后锁住武装：等黄线完全离开视野才重新武装
    int lost_streak_ = 0;       // 武装后，连续"真实检测"都未看到黄线的次数（看到一帧清零）
    int seen_streak_ = 0;       // 连续在近端看到黄线的帧数（够数才武装）
    int cooldown_ = 0;          // 停车触发后的冷却帧数，冷却期内不再武装
    int event_index_ = 0;       // 已触发过几次停车
};
