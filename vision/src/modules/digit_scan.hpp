// digit_scan.hpp — 数字贴纸识别（蓝圆矫正 + CNN + 位置槽位投票）
//
// 从 capture_cv.cpp 主循环里搬出来的那一块。搬出来的两个理由：
//   1) 它本来就已经是"异步"的：每 3 帧才算一次，决策层用上一次结果。原来靠一个
//      static vector 隐式实现，滞后多少不可控、也没人知道。现在做成显式的
//      "输入帧 + 采集时刻"，滞后变成一个可测量、可门限的量。
//   2) 它含同步磁盘 I/O（调试落盘）与 CNN 推理，不该占主控制线程的 33ms 预算。
//
// 本类**不管线程**：scan() 是同步的，调用方决定在哪个线程跑。
// capture_cv.cpp 用一个单槽 worker 驱动它（见那边的 DigitWorker）。
//
// 时间戳约定（与 modules/digit_target.hpp 一致）：
//   stamp_ms = 输入帧的采集时刻，不是 scan() 被调用/返回的时刻。
//   投票槽位的超时也按这个时刻算，否则过期结果会互相续命。
#pragma once

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "vision/hsv_targets.hpp"
#include "vision/sticker_digit.hpp"
#include "platform/tta_pool.hpp"   // TTA 变体分摊到 core0/core3

namespace trackmsg {

// 一张贴纸的识别结果。坐标都是**俯视图**（IPM 之后）坐标。
struct DigitOut {
    cv::Rect box;
    cv::Point2f aim{0.f, 0.f};   // 蓝圆拟合圆心 = 贴地位置，瞄准用
    int digit = 0;
    float prob = 0.f;
    bool decided = false;
    // v3.2（2026-11-27）：矫正成功了、但圆盘里没有字形（彩色字被归一化吃掉、
    // 或者本来就不是数字牌）。这类"有牌读不出"的必须报出来，否则决策层只看到
    // "没有观测"，白丢一次压牌机会。decision 层给它最低优先级。
    bool unreadable = false;
};

struct DigitScanResult {
    std::vector<DigitOut> items;
    std::int64_t stamp_ms = 0;   // 这批结果对应的输入帧采集时刻
    int frame_id = 0;            // 输入帧序号（调试：能看出滞后了几帧）
    bool ok = false;             // false = 本次扫描异常，items 已清空
};

class DigitScanner {
public:
    bool load(const std::string& param, const std::string& bin, int threads = 1)
    {
        ok_ = cnn_.load(param, bin, threads);
        return ok_;
    }

    bool ready() const { return ok_; }

    // 调试落盘：把前 N 张"CNN 真正看到的图"写到 /tmp，现场认错时直接看图定位。
    // 默认关。开的是环境变量 DIGIT_DUMP=1（原来是无条件开，SD 卡写入会顶到主循环）。
    void set_dump(int count) { dump_left_ = count; }

    // ipm_frame: 逆透视之后的 320x240 彩色图（贴纸在这上面才够大够圆）
    // dets:      在**逆透视前**的画幅上跑出来的检测结果，box 需要用 ipm_h 投过来
    // stamp_ms:  ipm_frame 的采集时刻
    void scan(const cv::Mat& ipm_frame, const std::vector<target::Det>& dets,
              const cv::Mat& ipm_h, int frame_id, std::int64_t stamp_ms,
              DigitScanResult& out)
    {
        out.items.clear();
        out.stamp_ms = stamp_ms;
        out.frame_id = frame_id;
        out.ok = false;
        if (!ok_ || ipm_frame.empty() || ipm_h.empty()) return;

        // 整块包 try/catch：数字识别是"锦上添花"，绝不能因为它抛异常把进程打死。
        try {
            for (const target::Det& d : dets) {
                if (d.cls != target::kSticker) continue;
                std::vector<cv::Point2f> quad{
                    {float(d.box.x), float(d.box.y)},
                    {float(d.box.x + d.box.width), float(d.box.y)},
                    {float(d.box.x + d.box.width), float(d.box.y + d.box.height)},
                    {float(d.box.x), float(d.box.y + d.box.height)}};
                cv::perspectiveTransform(quad, quad, ipm_h);
                const cv::Rect base = cv::boundingRect(quad);
                cv::Mat rect_img;
                std::string why;
                cv::Rect r = base;
                bool got = false;
                cv::Point2f aim_center;
                // 贴纸常常比检测框大（框可能只框住椭圆的一部分），逐级外扩重试，
                // 否则会被 Rectifier 判成 clipped（贴边）而白丢一张好图。
                for (float grow : {0.4f, 1.0f}) {
                    const int mx = std::max(6, static_cast<int>(base.width * grow));
                    const int my = std::max(6, static_cast<int>(base.height * grow));
                    r = cv::Rect(base.x - mx, base.y - my, base.width + 2 * mx,
                                 base.height + 2 * my) &
                        cv::Rect(0, 0, ipm_frame.cols, ipm_frame.rows);
                    if (r.width < 12 || r.height < 12) {
                        // 2026-12-01：这条 break 以前不记原因，导致日志里 why 一直是空的。
                        // 单独计数，才能判断"远景小牌被切图门限挡掉"到底占多少。
                        why = "roi_small";
                        ++diag_roi_small_;
                        break;
                    }
                    cv::Point2f local_center;   // 相对 r 的圆心，加上 r 偏移才是俯视图坐标
                    if (digit::Rectifier::rectify(ipm_frame(r), rect_img, &why, &local_center)) {
                        aim_center = cv::Point2f(local_center.x + r.x, local_center.y + r.y);
                        got = true;
                        break;
                    }
                }
                // 2026-12-01：**兜底**——两次常规尝试都失败后才补黑边再试一次。
                // 现场现象：车靠近时牌落在俯视图下沿被图像边界截断，椭圆贴到 ROI 边界
                // → Rectifier 判 clipped 直接放弃（实测 crop ok=0 / clipped=37）。
                //
                // 为什么放最后而不是放进上面的循环：循环里"一成功就 break"，
                // 被截断的牌补边后会**假成功**（半张牌被拉成 64×64），
                // 于是把 grow=1.0 那次本来能成功的好图挡掉——实测这样改完
                // crop ok 从 12 变成 27，但 27 张全部 unreadable、cnn_ok=0。
                // 放在最后，原来能识别的牌行为完全不变，只给截断的牌多一次机会。
                if (!got && r.width >= 12 && r.height >= 12) {
                    const cv::Mat roi = ipm_frame(r);
                    const int pad = std::max(6, std::max(roi.cols, roi.rows) / 3);
                    cv::Mat padded;
                    cv::copyMakeBorder(roi, padded, pad, pad, pad, pad,
                                       cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
                    ++diag_padded_;
                    cv::Point2f lc;
                    std::string why2;
                    if (digit::Rectifier::rectify(padded, rect_img, &why2, &lc)) {
                        aim_center = cv::Point2f(lc.x - pad + r.x, lc.y - pad + r.y);
                        got = true;
                    } else if (!why2.empty()) {
                        why = why2;
                    }
                }
                // --- 诊断（2026-11-29，2026-12-01 修正）---
                // 原来这行写在 `if (!got) continue;` 之后，于是只统计"成功"，
                // 名字却叫 rect_fail —— 数字反而对得上（57 = ok+unreadable+prob_low），
                // 差点让我们误判"切图丢了七成机会"。现在改成失败才计数。
                if (!got) {
                    ++diag_rect_fail_;
                    if (why.empty()) why = "unknown";
                    ++diag_why_[why];
                    continue;
                }
                ++diag_rect_ok_;
                // v3.2：先看圆盘里到底有没有字形。没有的话根本别进 CNN（它只会瞎猜
                // 一个数字，还会被投票器当真），直接报一条 unreadable 观测。
                // 判据与阈值见 digit::DigitCls::glyph_contrast()：圆内亮度/饱和度离散程度。
                // 正常牌实测 >=17.7，空白牌接近 0；阈值 12（不再要求字是白的）。
                const float gr = digit::DigitCls::glyph_contrast(rect_img);
                if (gr < digit::glyph_contrast_min_ref()) {
                    ++diag_unreadable_;
                    DigitOut o;
                    o.box = r;
                    o.aim = aim_center;
                    o.digit = 0;
                    o.prob = 0.f;
                    o.decided = false;
                    o.unreadable = true;
                    out.items.push_back(o);
                    continue;
                }
                int dg = 0;
                float pr = 0.f;
                // 2026-12-02：改成在 32×32 上直接推（infer32），
                // 这样 TTA 变体和原图走的是**完全相同**的路径，不会因为二次缩放产生偏差。
                cv::Mat small32;
                cv::resize(rect_img, small32, cv::Size(digit::kClsSize, digit::kClsSize),
                           0, 0, cv::INTER_AREA);
                float p8[digit::kClassCount] = {0.f};
                if (!cnn_.infer32(small32, dg, pr, p8)) continue;

                // --- TTA：只在"不确定"的帧上做，4 个变体分摊到 core0/core3 ---
                // 区间 [tta_lo, tta_hi]：太低说明图本身糊（救不回来），太高说明已经很确定。
                // 实测（val 139）：开 TTA 且 Δt 到 0.45 后，判定率 92.1%->95.0%、
                // 准确率 93.0%->93.9%，净收益 +3.6 点。
                if (digit::tta_enable_ref().load() && pr >= digit::tta_lo_ref().load() &&
                    pr <= digit::tta_hi_ref().load()) {
                    float acc[digit::kClassCount] = {0.f};
                    if (tta::Pool::instance().run(small32, acc) == 4) {
                        // 原图自己也算一票，5 个平均
                        int best = 0;
                        for (int c = 0; c < digit::kClassCount; ++c) {
                            acc[c] = (acc[c] + p8[c]) / 5.f;
                            if (acc[c] > acc[best]) best = c;
                        }
                        dg = best + 1;
                        pr = acc[best];
                        ++diag_tta_;
                    }
                }
                // --- 诊断：CNN 认出数字了，但概率低于投票接受阈值也会被丢掉 ---
                if (pr < digit::accept_prob_ref().load()) ++diag_cnn_low_;
                else ++diag_ok_;
                if (dump_left_ > 0) {
                    cv::imwrite("/tmp/hsv_rect_" + std::to_string(dump_seq_) + "_" +
                                    std::to_string(dg) + "_" +
                                    std::to_string(static_cast<int>(pr * 100.f)) + ".png",
                                rect_img);
                    --dump_left_;
                    ++dump_seq_;
                }
                // 投票槽位的超时按**观测时刻**算，不是处理时刻
                const auto* slot = voter_.update(aim_center.x, aim_center.y, dg, pr, stamp_ms);
                DigitOut o;
                o.box = r;
                o.aim = aim_center;
                o.digit = (slot && slot->digit) ? slot->digit : dg;
                o.prob = pr;
                o.decided = slot ? digit::DigitVoter::decided(*slot) : false;
                out.items.push_back(o);
            }
            out.ok = true;
        } catch (...) {
            out.items.clear();   // 吞掉：本次没有数字结果，主循环继续
            out.ok = false;
        }
        flush_diag();
    }

private:
    // ---- 诊断：把"牌看见了却没出数字"卡在哪一步统计出来 ----
    // 现场调试用。只在 2 秒窗口内有失败项时才打一行，不影响帧预算。
    void flush_diag()
    {
        const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now().time_since_epoch())
                             .count();
        if (diag_last_ms_ == 0) diag_last_ms_ = now;
        if (now - diag_last_ms_ < 2000) return;
        const int total = diag_rect_ok_ + diag_rect_fail_;
        if (total > 0) {
            std::string why;
            for (const auto& kv : diag_why_) {
                why += " ";
                why += kv.first;
                why += "=";
                why += std::to_string(kv.second);
            }
            // 一行看全：切图成功/失败（含各自原因）、CNN 概率分布、字形判读不出
            std::printf("[digit] 2s: crop ok=%d fail=%d roi_small=%d(%s) | "
                        "prob<%.2f=%d unread=%d cnn_ok=%d padded=%d tta=%d\n",
                        diag_rect_ok_, diag_rect_fail_, diag_roi_small_, why.c_str(),
                        digit::accept_prob_ref().load(), diag_cnn_low_, diag_unreadable_,
                        diag_ok_, diag_padded_, diag_tta_);
        }
        diag_rect_ok_ = 0;
        diag_rect_fail_ = 0;
        diag_roi_small_ = 0;
        diag_cnn_low_ = 0;
        diag_unreadable_ = 0;
        diag_ok_ = 0;
        diag_tta_ = 0;
        diag_padded_ = 0;
        diag_why_.clear();
        diag_last_ms_ = now;
    }

    digit::DigitCls cnn_;
    digit::DigitVoter voter_;
    bool ok_ = false;
    int dump_left_ = 0;
    int dump_seq_ = 0;
    int diag_rect_ok_ = 0;      // 切出 64x64 成功
    int diag_rect_fail_ = 0;    // 切图失败（含 roi_small / 椭圆拟合失败）
    int diag_roi_small_ = 0;    // 失败中"投影后 ROI < 12px"那一类
    int diag_padded_ = 0;       // 走了"补黑边再矫正"这条路的次数
    int diag_cnn_low_ = 0;
    int diag_unreadable_ = 0;
    int diag_ok_ = 0;
    int diag_tta_ = 0;      // 走了 TTA 的帧数（应远小于 cnn_ok 总数）
    std::map<std::string, int> diag_why_;
    std::int64_t diag_last_ms_ = 0;
};

}  // namespace trackmsg