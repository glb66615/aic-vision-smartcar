// YDLIDAR X3 / X3 Pro 串口驱动（最小实现，不依赖第三方库，不需要 ROS 包）
//
// 数据手册要点（YDLIDAR X3Pro 数据手册 V1.0）：
//   - 360° 三角测距扫描，UART 3.3V，**153600 bps**，8 数据位 / 1 停止位 / 无校验
//   - 单工：上电即连续吐数据，不需要启动命令；转速由 M_CTR 引脚 PWM（默认 6~8 Hz）
//   - 角度顺时针为正，零位角在雷达正前方
//
// 包格式（YDLidar 通用 0xAA55 协议）：
//   PH(2B) CT(1B) LSN(1B) FSA(2B) LSA(2B) CS(2B) S0..S(LSN-1)
//   PH = 0xAA 0x55；CT&0x01=0 正常包(=1 零位包)；LSN = 本包采样点数
//   FSA/LSA = 起止角（0.01° 的 2 倍）；CS = 两字节异或校验（顺序见下）
//   采样 2B（无强度）：Distance = S / 4         （mm，三角雷达）
//   采样 3B（有强度）：Distance = (S1<<8|S2)>>2 （mm），S0 的低 2 位 + S1 是强度
//
// 角度：Angle_FSA = (FSA>>1)/64 度，按包内点数线性插值到 LSA；
//       三角雷达再做二级修正 Angle += atan(21.8*(155.3-D)/(155.3*D))（弧度→度）。
#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include "platform/runtime_cpu.hpp"

namespace lidar {

// ---------------------------------------------------------------- 任意波特率
// X3 Pro 的 153600 不是标准 Bxxx 常量，必须用 Linux termios2 + BOTHER。
// 目标机的 <asm/termbits.h> 和 <termios.h> 不能同时包含（struct termios 重定义），
// 所以这里按内核 asm-generic/termbits.h 的布局自己定义一份 44 字节结构（板上验证过 sizeof=44）。
struct termios2_compat {
    unsigned int c_iflag;
    unsigned int c_oflag;
    unsigned int c_cflag;
    unsigned int c_lflag;
    unsigned char c_line;
    unsigned char c_cc[19];
    unsigned int c_ispeed;
    unsigned int c_ospeed;
};

#ifndef BOTHER
#define BOTHER 0x00001000
#endif
#ifndef CBAUD
#define CBAUD 0x0000100F
#endif
#ifndef CBAUDEX
#define CBAUDEX 0x00001000
#endif
// 注意：glibc 的 <sys/ioctl.h> 已经定义了 TCGETS2/TCSETS2，但引用的是它自己那份
// struct termios2（本机不完整）。这里换名字，直接用我们这个 44 字节结构算 ioctl 号，
// 两者算出来是同一个值（_IOR('T',0x2A,44B) = 0x802c542a）。
constexpr unsigned long kIoctlGetTermios2 = _IOR('T', 0x2A, struct termios2_compat);
constexpr unsigned long kIoctlSetTermios2 = _IOW('T', 0x2B, struct termios2_compat);

inline bool set_baud(int fd, int baud)
{
    termios2_compat tio{};
    if (ioctl(fd, kIoctlGetTermios2, &tio) != 0) {
        // 驱动不支持 termios2 → 退回标准速率（只在波特率是标准值时有用）
        termios std_tio{};
        if (tcgetattr(fd, &std_tio) != 0) return false;
        cfmakeraw(&std_tio);
        if (cfsetspeed(&std_tio, baud) != 0) return false;
        std_tio.c_cflag |= (CLOCAL | CREAD);
        return tcsetattr(fd, TCSANOW, &std_tio) == 0;
    }
    tio.c_cflag &= ~(CBAUD | CBAUDEX);
    tio.c_cflag |= (BOTHER | CLOCAL | CREAD | CS8);
    tio.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
    tio.c_iflag = 0;
    tio.c_oflag = 0;
    tio.c_lflag = 0;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    tio.c_ispeed = tio.c_ospeed = static_cast<unsigned int>(baud);
    if (ioctl(fd, kIoctlSetTermios2, &tio) != 0) return false;
    return true;
}

// ------------------------------------------------------------------ 数据结构
struct Point {
    float angle_deg;   // 0~360，0=雷达正前方，顺时针为正
    int dist_mm;       // 毫米；0 表示该点无效（不会进入 points）
};

struct Frame {
    std::uint64_t seq = 0;
    double hz = 0.0;   // 整圈扫描频率（零位包给的真实值，拿不到就是 0）
    std::vector<Point> points;
};

struct Status {
    bool connected = false;
    std::string device;
    std::string err;
    std::string mode = "-";   // "2B" / "3B"
    int baud = 0;
    double hz = 0.0;
    double fps = 0.0;
    std::uint64_t seq = 0;
    std::uint64_t packets = 0;
};

// --------------------------------------------------------------------- 解析器
// 只做字节流 → 整圈点云，不碰串口，方便离线单测。
class Parser {
public:
    void push(const std::uint8_t* data, std::size_t len, std::vector<Frame>& out);

    std::uint8_t sample_bytes() const { return sample_bytes_; }
    std::uint64_t packets_ok() const { return packets_ok_; }
    std::uint64_t packets_bad() const { return packets_bad_; }
    double hz() const { return hz_; }

private:
    bool checksum_ok(int bytes, const std::uint8_t* payload, std::uint8_t ct, std::uint8_t lsn,
                     std::uint16_t fsa, std::uint16_t lsa, std::uint16_t cs) const;
    void add_point(double angle_deg, int dist_mm, std::vector<Frame>& out);
    void emit(std::vector<Frame>& out);

    std::vector<std::uint8_t> buf_;
    std::vector<Point> current_;
    float last_angle_ = 0.0f;
    bool have_last_ = false;
    std::uint8_t sample_bytes_ = 0;   // 0=未定，2/3=已锁定采样字节数
    double hz_ = 0.0;
    std::uint64_t packets_ok_ = 0;
    std::uint64_t packets_bad_ = 0;
    std::uint64_t frame_seq_ = 0;
};

inline bool Parser::checksum_ok(int bytes, const std::uint8_t* payload, std::uint8_t ct,
                                std::uint8_t lsn, std::uint16_t fsa, std::uint16_t lsa,
                                std::uint16_t cs) const
{
    std::uint16_t calc = 0x55AA;   // PH：低字节 0xAA 在前
    calc ^= fsa;
    if (bytes == 2) {
        for (int i = 0; i < 2 * lsn; i += 2) {
            calc ^= static_cast<std::uint16_t>(payload[i] | (payload[i + 1] << 8));
        }
    } else {
        for (int i = 0; i < 3 * lsn; i += 3) {
            calc ^= payload[i];
            calc ^= static_cast<std::uint16_t>(payload[i + 1] | (payload[i + 2] << 8));
        }
    }
    calc ^= static_cast<std::uint16_t>((lsn << 8) | ct);
    calc ^= lsa;
    return calc == cs;
}

inline void Parser::emit(std::vector<Frame>& out)
{
    if (current_.size() >= 20) {          // 太短的一圈没有意义（多半是刚上电）
        Frame frame;
        frame.seq = ++frame_seq_;
        frame.hz = hz_;
        frame.points = current_;
        out.push_back(std::move(frame));
    }
    current_.clear();
}

inline void Parser::add_point(double angle_deg, int dist_mm, std::vector<Frame>& out)
{
    const float angle = static_cast<float>(angle_deg);
    // 角度回绕（359°→0°）= 新的一圈开始
    if (have_last_ && angle + 180.0f < last_angle_) emit(out);
    last_angle_ = angle;
    have_last_ = true;
    if (dist_mm > 0) {
        current_.push_back(Point{angle, dist_mm});
        if (current_.size() > 4000) emit(out);   // 兜底：脏数据不至于让一圈无限长
    }
}

inline void Parser::push(const std::uint8_t* data, std::size_t len, std::vector<Frame>& out)
{
    if (data == nullptr || len == 0) return;
    buf_.insert(buf_.end(), data, data + len);
    if (buf_.size() > 20000) {   // 缓冲上限，丢老数据保住新的
        buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(buf_.size() - 8000));
    }

    std::size_t pos = 0;
    while (pos + 10 <= buf_.size()) {
        // 找包头 0xAA 0x55
        std::size_t start = pos;
        while (start + 1 < buf_.size() &&
               !(buf_[start] == 0xAA && buf_[start + 1] == 0x55)) {
            ++start;
        }
        if (start + 1 >= buf_.size()) {
            pos = start;
            break;
        }
        pos = start;

        const std::uint8_t ct = buf_[pos + 2];
        const std::uint8_t lsn = buf_[pos + 3];
        const std::uint16_t fsa =
            static_cast<std::uint16_t>(buf_[pos + 4] | (buf_[pos + 5] << 8));
        const std::uint16_t lsa =
            static_cast<std::uint16_t>(buf_[pos + 6] | (buf_[pos + 7] << 8));
        const std::uint16_t cs_pkt =
            static_cast<std::uint16_t>(buf_[pos + 8] | (buf_[pos + 9] << 8));

        if (lsn == 0 || lsn > 200) {   // 长度明显非法 → 重新找包头
            ++pos;
            continue;
        }

        // 采样字节数：先试上次锁定的，失败再试另一种（兼容 2B/3B 两种 X3 固件）
        const int candidates[2] = {
            sample_bytes_ == 3 ? 3 : 2,
            sample_bytes_ == 3 ? 2 : 3};
        bool accepted = false;
        bool need_more = false;
        for (int c = 0; c < 2 && !accepted; ++c) {
            const int bytes = candidates[c];
            const std::size_t need = 10 + static_cast<std::size_t>(lsn) * bytes;
            if (pos + need > buf_.size()) {
                need_more = true;
                continue;
            }
            const std::uint8_t* payload = buf_.data() + pos + 10;
            if (!checksum_ok(bytes, payload, ct, lsn, fsa, lsa, cs_pkt)) continue;

            sample_bytes_ = static_cast<std::uint8_t>(bytes);
            accepted = true;
            if ((ct & 0x01) != 0 && lsn == 1) {
                // 零位包：这一圈结束，顺便拿到真实的扫描频率
                hz_ = static_cast<double>(ct >> 1) / 10.0;
                emit(out);
            } else {
                const double fsa_deg = static_cast<double>(fsa >> 1) / 64.0;
                const double lsa_deg = static_cast<double>(lsa >> 1) / 64.0;
                double diff = lsa_deg - fsa_deg;
                if (diff < 0.0) diff += 360.0;
                for (int i = 0; i < lsn; ++i) {
                    int dist = 0;
                    if (bytes == 2) {
                        const std::uint16_t sample = static_cast<std::uint16_t>(
                            payload[2 * i] | (payload[2 * i + 1] << 8));
                        dist = sample / 4;
                    } else {
                        const std::uint16_t sample = static_cast<std::uint16_t>(
                            payload[3 * i + 1] | (payload[3 * i + 2] << 8));
                        dist = sample >> 2;
                    }
                    double angle = (lsn > 1) ? (fsa_deg + diff * i / (lsn - 1)) : fsa_deg;
                    if (dist > 0) {
                        // 三角测距的二级角度修正（官方程式，155.3mm 是本雷达的标定基准）
                        angle += std::atan(21.8 * (155.3 - dist) / (155.3 * dist)) * 180.0 / M_PI;
                    }
                    if (angle >= 360.0) angle -= 360.0;
                    if (angle < 0.0) angle += 360.0;
                    add_point(angle, dist, out);
                }
            }
            ++packets_ok_;
            pos += need;
            break;
        }
        if (accepted) continue;
        if (need_more) break;   // 数据还没收全，等下一次 read
        ++packets_bad_;
        ++pos;                  // 校验失败：丢一个字节重新同步
    }
    if (pos > 0) buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(pos));
}

// ----------------------------------------------------------------- 设备自动发现
inline std::string pick_device()
{
    namespace fs = std::filesystem;
    // 优先用 by-id：USB 转串口重插后 ttyUSB 编号会变
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator("/dev/serial/by-id", ec)) {
        const std::string name = entry.path().filename().string();
        if (name.find("YDLIDAR") != std::string::npos ||
            name.find("ydlidar") != std::string::npos ||
            name.find("CP210") != std::string::npos ||
            name.find("CH340") != std::string::npos ||
            name.find("CH910") != std::string::npos) {
            return entry.path().string();
        }
    }
    for (int i = 0; i < 8; ++i) {
        const std::string path = "/dev/ttyUSB" + std::to_string(i);
        if (fs::exists(path)) return path;
    }
    return {};
}

// ---------------------------------------------------------------------- 驱动
class Driver {
public:
    Driver() = default;
    ~Driver() { stop(); }
    Driver(const Driver&) = delete;
    Driver& operator=(const Driver&) = delete;

    // device 为空 → 自动找 /dev/ttyUSB*；baud 传 0 → 默认 153600（手册值）
    void start(const std::string& device, int baud, int core = runtime::kLidar)
    {
        if (running_.exchange(true)) return;
        device_ = device;
        baud_ = baud;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            status_ = Status{};
            status_.device = device;
            status_.baud = baud;
        }
        thread_ = std::thread(&Driver::run, this, core);
    }

    void stop()
    {
        if (!running_.exchange(false)) return;
        if (thread_.joinable()) thread_.join();
    }

    std::shared_ptr<const Frame> latest() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_;
    }

    Status status() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return status_;
    }

private:
    void set_error(const std::string& err)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        status_.err = err;
    }

    void publish(const Frame& frame)
    {
        auto copy = std::make_shared<Frame>(frame);
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = copy;
        status_.connected = true;
        status_.seq = frame.seq;
        if (frame.hz > 0.0) status_.hz = frame.hz;
    }

    int open_port(const std::string& device, int baud, std::string& err)
    {
        const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            err = std::string("open 失败: ") + std::strerror(errno);
            return -1;
        }
        if (!set_baud(fd, baud)) {
            err = std::string("设置波特率失败: ") + std::strerror(errno);
            ::close(fd);
            return -1;
        }
        return fd;
    }

    void run(int core)
    {
        runtime::pin_current_thread(core);

        std::vector<int> bauds;
        if (baud_ > 0) bauds.push_back(baud_);
        for (const int candidate : {153600, 128000, 115200, 230400, 460800, 256000}) {
            if (std::find(bauds.begin(), bauds.end(), candidate) == bauds.end()) {
                bauds.push_back(candidate);
            }
        }
        std::size_t baud_index = 0;
        std::string device = device_;

        while (running_.load()) {
            if (device.empty()) device = pick_device();
            if (device.empty()) {
                set_error("没找到串口设备（/dev/ttyUSB*），雷达没插？");
                std::this_thread::sleep_for(std::chrono::milliseconds(1500));
                continue;
            }
            const int baud = bauds[baud_index % bauds.size()];
            std::string err;
            const int fd = open_port(device, baud, err);
            if (fd < 0) {
                set_error(err + " @ " + device);
                std::this_thread::sleep_for(std::chrono::milliseconds(1500));
                continue;
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                status_.connected = true;
                status_.device = device;
                status_.baud = baud;
                status_.err.clear();
            }
            std::cout << "[lidar] 打开 " << device << " @" << baud << " baud (core "
                      << core << ")" << std::endl;

            Parser parser;
            const auto opened_at = std::chrono::steady_clock::now();
            auto fps_t0 = opened_at;
            int frames_window = 0;
            bool keep_running = true;

            while (running_.load() && keep_running) {
                pollfd pfd{fd, POLLIN, 0};
                const int ready = poll(&pfd, 1, 200);
                if (ready < 0) {
                    if (errno == EINTR) continue;
                    set_error(std::string("poll 失败: ") + std::strerror(errno));
                    keep_running = false;
                    break;
                }
                if (ready > 0 && (pfd.revents & POLLIN) != 0) {
                    std::uint8_t buffer[4096];
                    const ssize_t got = ::read(fd, buffer, sizeof(buffer));
                    if (got > 0) {
                        std::vector<Frame> frames;
                        parser.push(buffer, static_cast<std::size_t>(got), frames);
                        for (const Frame& frame : frames) {
                            ++frames_window;
                            publish(frame);
                        }
                    } else if (got == 0) {
                        set_error("串口被对端关闭");
                        keep_running = false;
                    } else if (errno != EAGAIN && errno != EINTR) {
                        set_error(std::string("读串口失败: ") + std::strerror(errno));
                        keep_running = false;
                    }
                }
                // 自动波特率：3 秒内一个合法包都没有，就换下一个候选速率
                if (parser.packets_ok() == 0 && parser.packets_bad() > 0 &&
                    std::chrono::steady_clock::now() - opened_at > std::chrono::seconds(2)) {
                    ++baud_index;
                    set_error("没有合法数据包，换下一个波特率");
                    std::cout << "[lidar] " << baud << " baud 无有效包，尝试 "
                              << bauds[baud_index % bauds.size()] << std::endl;
                    keep_running = false;
                } else if (parser.packets_ok() == 0 &&
                           std::chrono::steady_clock::now() - opened_at >
                               std::chrono::seconds(4)) {
                    ++baud_index;
                    set_error("串口没有任何数据，换下一个波特率");
                    std::cout << "[lidar] " << baud << " baud 无数据，尝试 "
                              << bauds[baud_index % bauds.size()] << std::endl;
                    keep_running = false;
                }

                const auto now = std::chrono::steady_clock::now();
                if (now - fps_t0 >= std::chrono::seconds(1)) {
                    const double seconds =
                        std::chrono::duration<double>(now - fps_t0).count();
                    std::lock_guard<std::mutex> lock(mutex_);
                    status_.fps = frames_window / std::max(0.001, seconds);
                    status_.hz = parser.hz();
                    status_.mode = parser.sample_bytes() == 3
                                       ? "3B"
                                       : (parser.sample_bytes() == 2 ? "2B" : "-");
                    status_.packets = parser.packets_ok();
                    frames_window = 0;
                    fps_t0 = now;
                }
            }
            ::close(fd);
            {
                std::lock_guard<std::mutex> lock(mutex_);
                status_.connected = false;
                if (status_.err.empty()) status_.err = "串口断开";
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
    }

    std::atomic<bool> running_{false};
    std::thread thread_;
    std::string device_;
    int baud_ = 0;
    mutable std::mutex mutex_;
    std::shared_ptr<const Frame> latest_;
    Status status_;
};

}  // namespace lidar
