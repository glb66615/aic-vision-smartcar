// digit_worker.hpp — 把数字识别挪出主控制线程的单槽 worker
//
// 为什么可以挪：识别本来就是 10Hz（每 3 帧一次），决策层用上一次结果，
// 时间预算早就容忍滞后了。原来这个"异步"是靠 main 里一个 static vector 隐式实现的。
//
// 为什么是单槽而不是队列：识别要的是**最新画面**。主线程投不进去（worker 正忙）
// 就直接丢掉这一帧，下一帧再投；积压的旧帧算出来也是过期观测，没有价值。
//
// 为什么不把帧内流水线也这样拆：见 capture_cv.cpp 里换掉 YOLO 的那段注释——
// Zero 2W 上总负载一高，USB 摄像头会被饿到静默停流。核已经分好了
// （主线程 core1 / 编码 core2 / 雷达+控制口 core3 / 系统+ROS core0），
// 这里只是把一块**本来就异步**的活放到编码核的空闲时间里，不增加瞬时峰值负载。
#pragma once

#include <opencv2/opencv.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include "modules/digit_scan.hpp"
#include "platform/runtime_cpu.hpp"
#include "vision/hsv_targets.hpp"

namespace trackmsg {

class DigitWorker {
public:
    DigitWorker() = default;
    ~DigitWorker() { stop(); }
    DigitWorker(const DigitWorker&) = delete;
    DigitWorker& operator=(const DigitWorker&) = delete;

    // scanner 的生命周期必须长于本 worker（调用方持有，stop() 之后才析构）
    void start(DigitScanner* scanner, int core)
    {
        if (running_.exchange(true)) return;
        scanner_ = scanner;
        thread_ = std::thread([this, core]() {
            runtime::pin_current_thread(core);
            loop();
        });
    }

    void stop()
    {
        if (!running_.exchange(false)) return;
        cv_.notify_all();
        if (thread_.joinable()) thread_.join();
    }

    // 主线程投一份输入。worker 正忙或已有待处理输入 -> 返回 false，本帧丢掉。
    // frame / h 都 clone：主线程下一帧就会改写它们。
    bool submit(const cv::Mat& frame, const std::vector<target::Det>& dets,
                const cv::Mat& h, int frame_id, std::int64_t stamp_ms)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (busy_ || job_pending_) return false;
        job_.frame = frame.clone();
        job_.dets = dets;
        job_.h = h.clone();
        job_.frame_id = frame_id;
        job_.stamp_ms = stamp_ms;
        job_pending_ = true;
        cv_.notify_one();
        return true;
    }

    // 主线程取最新算完的结果。没有新结果返回 false，调用方沿用上一份
    // （沿用是安全的：决策层按 stamp_ms 判年龄，过期自然不会被采信）。
    bool take(DigitScanResult& out)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!result_ready_) return false;
        out = std::move(result_);
        result_ready_ = false;
        return true;
    }

private:
    struct Job {
        cv::Mat frame;
        std::vector<target::Det> dets;
        cv::Mat h;
        int frame_id = 0;
        std::int64_t stamp_ms = 0;
    };

    void loop()
    {
        while (running_.load()) {
            Job job;
            {
                std::unique_lock<std::mutex> lock(mtx_);
                cv_.wait_for(lock, std::chrono::milliseconds(100),
                             [this] { return job_pending_ || !running_.load(); });
                if (!running_.load()) return;
                if (!job_pending_) continue;
                job = std::move(job_);
                job_pending_ = false;
                busy_ = true;
            }
            DigitScanResult result;
            scanner_->scan(job.frame, job.dets, job.h, job.frame_id, job.stamp_ms, result);
            {
                std::lock_guard<std::mutex> lock(mtx_);
                result_ = std::move(result);
                result_ready_ = true;
                busy_ = false;
            }
        }
    }

    DigitScanner* scanner_ = nullptr;
    std::mutex mtx_;
    std::condition_variable cv_;
    Job job_;
    DigitScanResult result_;
    bool job_pending_ = false;
    bool busy_ = false;
    bool result_ready_ = false;
    std::atomic<bool> running_{false};
    std::thread thread_;
};

}  // namespace trackmsg