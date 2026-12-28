// 简易 MJPEG 推流：HTTP multipart/x-mixed-replace，浏览器直接打开端口即可看画面。
// 帧序号去重：没有新帧时不重复编码；每个客户端一个线程，退出时自动回收。
#pragma once

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>

#include "platform/runtime_cpu.hpp"

class MJPEGStreamer {
public:
    // jpeg_quality：预览端口的编码质量（掩码/原始画面用低质量即可，省 core2 的编码时间）。
    MJPEGStreamer(int port, int jpeg_quality = 80)
        : port_(port), server_fd_(-1), running_(false), boundary_("FRAME"),
          jpeg_quality_(jpeg_quality) {}
    ~MJPEGStreamer() { stop(); }

    // 是否有人真正在看：没人看时调用方可以整体跳过绘制/克隆，避免每帧白干。
    bool hasClient() const { return client_count_.load(std::memory_order_relaxed) > 0; }

    // socket/bind/listen 失败返回 false（fd 已清理），调用方应中止启动而不是带死流继续跑。
    bool start() {
        if (running_) return true;
        server_fd_ = socket(AF_INET, SOCK_STREAM, 0);
        if (server_fd_ < 0) {
            perror("socket failed");
            return false;
        }
        int opt = 1;
        setsockopt(server_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
        struct sockaddr_in addr;
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port = htons(port_);
        if (bind(server_fd_, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
            // 关闭后必须把 fd 置 -1：否则析构/stop() 会再 close 一次已经释放的编号，
            // 若这期间别的线程恰好拿到同一个 fd，就会把无关的 socket 关掉。
            perror("bind failed");
            close(server_fd_);
            server_fd_ = -1;
            return false;
        }
        if (listen(server_fd_, 10) < 0) {
            perror("listen failed");
            close(server_fd_);
            server_fd_ = -1;
            return false;
        }
        running_ = true;
        server_thread_ = std::thread(&MJPEGStreamer::serverLoop, this);
        std::cout << "MJPEG Streamer listening on port " << port_ << std::endl;
        return true;
    }

    void stop() {
        running_ = false;
        if (server_thread_.joinable()) server_thread_.join();
        {
            std::lock_guard<std::mutex> lock(clients_mutex_);
            for (const int client_sock : client_sockets_) {
                shutdown(client_sock, SHUT_RDWR);
            }
        }
        for (auto& worker : client_workers_) {
            if (worker.thread.joinable()) worker.thread.join();
        }
        client_workers_.clear();
        client_sockets_.clear();
        if (server_fd_ >= 0) {
            close(server_fd_);
            server_fd_ = -1;
        }
    }

    // 生产者只拷一次：拷完把所有权交给 shared_ptr，客户端线程直接读同一块内存。
    // 原来 updateFrame 拷一次、每个客户端出帧时又 clone 一次（320x240 三通道 ≈230KB/次）。
    void updateFrame(const cv::Mat& frame) {
        auto copy = std::make_shared<cv::Mat>(frame.clone());
        std::lock_guard<std::mutex> lock(frame_mutex_);
        current_frame_ = std::move(copy);
        ++frame_seq_;
    }

private:
    struct ClientWorker {
        std::thread thread;
        std::shared_ptr<std::atomic<bool>> finished;
    };

    static bool sendAll(int socket_fd, const void* data, size_t size) {
        const char* bytes = static_cast<const char*>(data);
        size_t sent = 0;
        while (sent < size) {
            const ssize_t result = send(
                socket_fd, bytes + sent, size - sent, MSG_NOSIGNAL);
            if (result < 0 && errno == EINTR) continue;
            if (result <= 0) return false;
            sent += static_cast<size_t>(result);
        }
        return true;
    }

    void serveClient(int client_sock, std::shared_ptr<std::atomic<bool>> finished) {
        // 编码/发送线程固定到 core 2（识别线程在 core 1，互不抢核）
        runtime::pin_current_thread(runtime::kEncode);
        // 退出时把 finished 置位，交给 serverLoop 回收线程对象
        struct FinishGuard {
            std::shared_ptr<std::atomic<bool>> flag;
            ~FinishGuard() { if (flag) flag->store(true); }
        } guard{std::move(finished)};

        timeval send_timeout{};
        send_timeout.tv_usec = 250000;
        bool client_connected = setsockopt(
            client_sock, SOL_SOCKET, SO_SNDTIMEO,
            &send_timeout, sizeof(send_timeout)) == 0;
        std::string header = "HTTP/1.0 200 OK\r\n"
                        "Server: MJPEGStreamer\r\n"
                        "Content-Type: multipart/x-mixed-replace; boundary=" + boundary_ + "\r\n\r\n";
        client_connected = client_connected &&
            sendAll(client_sock, header.c_str(), header.size());
        std::uint64_t last_seq = 0;
        while (running_ && client_connected) {
            // 只有出现新帧才编码+发送：没有新帧时不再重复编码同一张图；
            // 共享指针保证编码期间生产者换帧也不会把这块内存回收/复用。
            std::shared_ptr<const cv::Mat> frame;
            {
                std::lock_guard<std::mutex> lock(frame_mutex_);
                if (frame_seq_ != last_seq && current_frame_ && !current_frame_->empty()) {
                    frame = current_frame_;
                    last_seq = frame_seq_;
                }
            }
            if (!frame) {
                usleep(5000);
                continue;
            }
            // 同一帧只编码一次：第一个拿到该 seq 的客户端负责编码，其余直接复用这块 JPEG。
            // 否则 N 个标签页会把同一画面各编一遍，全压在 core2 上把编码线程池挤爆（表现为画面卡死）。
            std::shared_ptr<const std::vector<uchar>> jpeg;
            {
                std::lock_guard<std::mutex> lock(encode_mutex_);
                if (encoded_seq_ != last_seq || !encoded_jpeg_) {
                    auto buf = std::make_shared<std::vector<uchar>>();
                    if (!cv::imencode(
                            ".jpg", *frame, *buf, {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_})) {
                        client_connected = false;
                        break;
                    }
                    encoded_jpeg_ = std::move(buf);
                    encoded_seq_ = last_seq;
                }
                jpeg = encoded_jpeg_;
            }
            std::string part_header = "--" + boundary_ + "\r\n"
                                "Content-Type: image/jpeg\r\n"
                                "Content-Length: " + std::to_string(jpeg->size()) + "\r\n\r\n";
            client_connected =
                sendAll(client_sock, part_header.c_str(), part_header.size()) &&
                sendAll(client_sock, jpeg->data(), jpeg->size()) &&
                sendAll(client_sock, "\r\n", 2);
            usleep(5000);
        }
        std::lock_guard<std::mutex> lock(clients_mutex_);
        const auto client = std::find(client_sockets_.begin(), client_sockets_.end(), client_sock);
        if (client != client_sockets_.end()) {
            client_sockets_.erase(client);
        }
        close(client_sock);
        client_count_.fetch_sub(1, std::memory_order_relaxed);
    }

    // 回收已经结束的客户端线程（必须在持锁外 join，否则会与线程退出路径互锁）
    void pruneFinishedClients() {
        std::vector<ClientWorker> finished;
        {
            std::lock_guard<std::mutex> lock(clients_mutex_);
            auto tail = std::remove_if(
                client_workers_.begin(), client_workers_.end(),
                [&finished](ClientWorker& worker) {
                    if (worker.finished && worker.finished->load()) {
                        finished.push_back(std::move(worker));
                        return true;
                    }
                    return false;
                });
            client_workers_.erase(tail, client_workers_.end());
        }
        for (auto& worker : finished) {
            if (worker.thread.joinable()) {
                worker.thread.join();
            }
        }
    }

    void serverLoop() {
        runtime::pin_current_thread(runtime::kEncode);
        while (running_) {
            pollfd descriptor{server_fd_, POLLIN, 0};
            const int ready = poll(&descriptor, 1, 200);
            if (!running_) break;
            if (ready < 0 && errno == EINTR) continue;
            if (ready < 0) {
                perror("MJPEG poll failed");
                continue;
            }
            if (ready == 0) continue;
            if ((descriptor.revents & POLLIN) == 0) continue;
            sockaddr_in client_addr{};
            socklen_t len = sizeof(client_addr);
            const int client_sock =
                accept(server_fd_, (struct sockaddr*)&client_addr, &len);
            if (client_sock < 0) {
                if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
                    perror("MJPEG accept failed");
                }
                continue;
            }
            // 浏览器连接后先发 HTTP GET 请求头；这里读掉它，否则请求会一直堆在内核 Recv-Q 里
            // （表现为 ss 看到 Recv-Q 非零而画面不动）。不解析内容，只清缓冲。
            {
                timeval recv_timeout{};
                recv_timeout.tv_usec = 100000;
                setsockopt(client_sock, SOL_SOCKET, SO_RCVTIMEO, &recv_timeout, sizeof(recv_timeout));
                char req[1024];
                // 只读一次：HTTP 头一般小于 1KB，足够把 GET 行和常见头清掉。
                (void)recv(client_sock, req, sizeof(req), 0);
            }
            {
                auto finished = std::make_shared<std::atomic<bool>>(false);
                client_count_.fetch_add(1, std::memory_order_relaxed);
                std::lock_guard<std::mutex> lock(clients_mutex_);
                client_sockets_.push_back(client_sock);
                ClientWorker worker;
                worker.finished = finished;
                worker.thread = std::thread(
                    &MJPEGStreamer::serveClient, this, client_sock, finished);
                client_workers_.push_back(std::move(worker));
            }
            pruneFinishedClients();
        }
    }

    int port_;
    int server_fd_;
    std::atomic<bool> running_;
    std::string boundary_;
    // 在线客户端数：capture_cv 用它决定这一帧要不要绘制/克隆预览图（没有人看就不画）。
    std::atomic<int> client_count_{0};
    int jpeg_quality_;
    // 生产者拷好的帧（shared_ptr 让多个客户端线程 + 生产者安全共享，无需各自 clone）
    std::shared_ptr<const cv::Mat> current_frame_;
    // 帧序号：客户端据此判断"有没有新帧"，避免同一帧被反复编码
    std::uint64_t frame_seq_ = 0;
    std::mutex frame_mutex_;
    // 同一帧的 JPEG 编码结果：多客户端共享，保证每个 seq 只编码一次（避免重复编码挤爆 core2）
    std::shared_ptr<const std::vector<uchar>> encoded_jpeg_;
    std::uint64_t encoded_seq_ = 0;
    std::mutex encode_mutex_;
    std::thread server_thread_;
    // 每个客户端一个线程；finished 标记用于回收已结束的线程（否则每次刷新网页泄漏一个）
    std::vector<ClientWorker> client_workers_;
    std::vector<int> client_sockets_;
    std::mutex clients_mutex_;
};
