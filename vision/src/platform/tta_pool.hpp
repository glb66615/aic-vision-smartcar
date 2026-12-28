// tta_pool.hpp — TTA 的并行执行池（2026-12-02）
//
// 为什么需要它：
//   TTA×5 是 5 倍推理量。全压在 core2（MJPEG 编码 + 数字 worker）上会把它顶满，
//   而编码被挤的直接后果是 MJPEG 卡顿、乃至 USB 摄像头被饿到静默停流
//   （digit_worker.hpp 里记过这个坑）。
//
// 分工（沿用 runtime_cpu.hpp 的核定义）：
//   core 0  系统 + ROS2      ← 辅助线程 A：算变体 0、2
//   core 1  主循环（30fps）   ← **绝不碰**
//   core 2  编码 + worker     ← worker 自己算原图，不跑变体
//   core 3  雷达 + 控制口     ← 辅助线程 B：算变体 1、3
//
// 这样单核只增加约 30%，实时关键路径（core1）一点不受影响。
//
// 安全设计：
//   1. 变体图像用 shared_ptr 持有 —— 主线程超时返回后，慢的线程也不会读到野指针。
//   2. run() 有超时（kTimeoutMs），超时就返回 0，调用方退回"只用原图"，不会卡死 worker。
//   3. 每个线程各自持有一个 DigitCls（各自的 ncnn::Net），不做共享，避免 ncnn 线程安全问题。
//   4. 当前默认启用（digit_tta_enable=1）；关闭时 tta_enable_ref() 为 false，不会走到这里。
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "platform/runtime_cpu.hpp"
#include "vision/sticker_digit.hpp"

namespace tta {

class Pool {
public:
    static Pool& instance()
    {
        static Pool p;
        return p;
    }

    // 幂等：重复调用直接返回上次结果
    bool start(const std::string& param, const std::string& bin,
               int core_a = runtime::kOs, int core_b = runtime::kLidar)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (running_) return ok_;
        ok_ = true;
        for (int i = 0; i < kThreads; ++i) {
            workers_[i].core = (i == 0) ? core_a : core_b;
            if (!workers_[i].cnn.load(param, bin, 1)) {   // 单线程推理，绑核才有意义
                std::printf("[tta] 线程%d 模型加载失败，TTA 不可用\n", i);
                ok_ = false;
            }
        }
        if (!ok_) return false;
        running_ = true;
        for (int i = 0; i < kThreads; ++i) {
            threads_[i] = std::thread([this, i]() { loop(i); });
        }
        std::printf("[tta] 已启动：变体分摊到 core%d + core%d（主循环 core1 不受影响）\n",
                    core_a, core_b);
        return true;
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lk(mtx_);
            if (!running_) return;
            running_ = false;
        }
        cv_.notify_all();
        for (auto& t : threads_) {
            if (t.joinable()) t.join();
        }
        std::printf("[tta] 已停止\n");
    }

    bool ready() const { return running_.load(); }

    // 同步执行 4 个变体，把各自的 8 类概率累加进 acc[8]（调用方自己再加原图那份）。
    // 返回实际完成的变体数：4=全部成功；0=没启动/超时/失败（调用方应退回只用原图）。
    int run(const cv::Mat& img32, float acc[8])
    {
        if (!running_.load() || img32.empty()) return 0;
        auto vs = std::make_shared<std::vector<cv::Mat>>();
        digit::DigitCls::variants32(img32, *vs);
        if (static_cast<int>(vs->size()) != kVariants) return 0;

        {
            std::lock_guard<std::mutex> lk(mtx_);
            jobs_ = vs;                 // shared_ptr 拷贝，线程安全
            gen_ += 1;
            done_ = 0;
        }
        cv_.notify_all();

        std::unique_lock<std::mutex> lk(mtx_);
        const bool finished = done_cv_.wait_for(
            lk, std::chrono::milliseconds(kTimeoutMs),
            [this]() { return done_ >= kVariants; });
        if (!finished) return 0;        // 超时：放弃这一次，调用方退回原图

        for (int v = 0; v < kVariants; ++v) {
            for (int c = 0; c < digit::kClassCount; ++c) acc[c] += results_[v][c];
        }
        return kVariants;
    }

private:
    static constexpr int kThreads = 2;
    static constexpr int kVariants = 4;
    static constexpr int kTimeoutMs = 80;   // 单张牌 4 个变体，正常 ~15ms

    struct Worker {
        digit::DigitCls cnn;
        int core = -1;
        int last_gen = 0;
    };

    void loop(int idx)
    {
        runtime::pin_current_thread(workers_[idx].core);
        std::unique_lock<std::mutex> lk(mtx_);
        while (true) {
            cv_.wait(lk, [&]() { return !running_ || gen_ != workers_[idx].last_gen; });
            if (!running_) break;
            const int g = gen_;
            workers_[idx].last_gen = g;
            auto job = jobs_;            // 拷贝 shared_ptr：即使主线程超时返回，图也还活着
            lk.unlock();

            for (int k = 0; k < 2; ++k) {
                const int slot = idx + k * kThreads;
                float p8[digit::kClassCount] = {0.f};
                if (job && slot < static_cast<int>(job->size())) {
                    const cv::Mat& im = (*job)[slot];
                    int dg = 0;
                    float pr = 0.f;
                    if (!workers_[idx].cnn.infer32(im, dg, pr, p8)) {
                        for (int c = 0; c < digit::kClassCount; ++c) p8[c] = 0.f;
                    }
                }
                for (int c = 0; c < digit::kClassCount; ++c) results_[slot][c] = p8[c];

                {
                    std::lock_guard<std::mutex> g2(mtx_);
                    // 只在"仍是同一批"时计数：主线程若已超时返回并发起了新一批，
                    // 这个慢线程的收尾不能再算进新批次的进度里。
                    if (g == gen_) {
                        done_ += 1;
                        if (done_ >= kVariants) done_cv_.notify_one();
                    }
                }
            }
            lk.lock();
        }
    }

    mutable std::mutex mtx_;
    std::condition_variable cv_;       // 主线程 -> 辅助线程：有新批次
    std::condition_variable done_cv_;  // 辅助线程 -> 主线程：本批完成
    std::atomic<bool> running_{false};
    bool ok_ = false;
    int gen_ = 0;
    int done_ = 0;
    std::shared_ptr<const std::vector<cv::Mat>> jobs_;
    float results_[kVariants][digit::kClassCount] = {};
    Worker workers_[kThreads];
    std::thread threads_[kThreads];
};

// 生命周期由 capture_cv 显式管理：start() 在模型加载后，stop() 在退出前。

}  // namespace tta
