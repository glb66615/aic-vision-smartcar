#include <cerrno>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <deque>
#include <fstream>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <fcntl.h>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <termios.h>
#include <unistd.h>
#include <vector>
#include <atomic>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "track_robot/serial_protocol.hpp"

// 串口桥：视觉偏差 -> 下位机，下位机遥测 -> /vehicle/telemetry
//   发：0x01 心跳（每 200ms 周期，断链兼作重连握手）、
//       0x02 停车（黄线停车：连发 5 帧、每 30ms 一帧，**不等 0x12 回执**，发完立刻恢复偏差帧）、
//       0x06 循迹偏差（float32 ±100，30ms 节拍）
//   收：0x81 心跳应答、0x10 姿态、0x11 轮速里程、0x12 停车完成（只记日志，不再等它）
//   协议细节见 include/track_robot/serial_protocol.hpp
class SerialBridgeNode : public rclcpp::Node
{
public:
  SerialBridgeNode()
  : Node("serial_bridge")
  {
    device_ = declare_parameter<std::string>("device", "");
    if (device_.empty()) {
      RCLCPP_WARN(
        get_logger(),
        "Serial disabled: set the device parameter after identifying the Orange Pi UART device");
    } else if (!openPort()) {
      // 串口没插/设备名写错时不要直接崩溃：降级为"只收消息不控制"，
      // 否则 systemd 会陷入反复重启
      RCLCPP_ERROR(
        get_logger(),
        "Serial device '%s' is unavailable; running WITHOUT serial control",
        device_.c_str());
    }

    steer_subscription_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "/track/steer_cmd", 10,
      std::bind(&SerialBridgeNode::updateSteer, this, std::placeholders::_1));
    action_subscription_ = create_subscription<std_msgs::msg::UInt8>(
      "/control/action", 10,
      std::bind(&SerialBridgeNode::sendAction, this, std::placeholders::_1));
    telemetry_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/vehicle/telemetry", 20);
    if (serial_fd_ >= 0) {
      steer_timer_ = create_wall_timer(
        std::chrono::milliseconds(30),
        std::bind(&SerialBridgeNode::sendSteer, this));
      stop_timer_ = create_wall_timer(
        std::chrono::milliseconds(30),
        std::bind(&SerialBridgeNode::sendPendingStop, this));
      // 最终停车（0x03）：下位机不回执，只要锁存了就每 30ms 一直重发，直到进程重启
      final_stop_timer_ = create_wall_timer(
        std::chrono::milliseconds(30),
        std::bind(&SerialBridgeNode::sendFinalStop, this));
      link_timer_ = create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&SerialBridgeNode::maintainLink, this));
      // 100ms 心跳：capture_cv 可能比串口桥晚起，靠心跳把当前车况补发给它
      telemetry_timer_ = create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&SerialBridgeNode::publishTelemetry, this));
      reader_running_ = true;
      reader_thread_ = std::thread(&SerialBridgeNode::readerLoop, this);
    }
    trace_timer_ = create_wall_timer(
      std::chrono::milliseconds(200),
      std::bind(&SerialBridgeNode::flushTrace, this));
  }

  ~SerialBridgeNode() override
  {
    reader_running_ = false;
    if (reader_thread_.joinable()) {
      reader_thread_.join();
    }
    if (serial_fd_ >= 0) {
      close(serial_fd_);
    }
  }

private:
  bool openPort()
  {
    serial_fd_ = open(device_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    if (serial_fd_ < 0) {
      RCLCPP_ERROR(
        get_logger(), "Cannot open serial device '%s': %s",
        device_.c_str(), std::strerror(errno));
      return false;
    }

    termios settings{};
    if (tcgetattr(serial_fd_, &settings) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr failed: %s", std::strerror(errno));
      close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }

    cfmakeraw(&settings);
    cfsetispeed(&settings, B115200);
    cfsetospeed(&settings, B115200);
    settings.c_cflag &= static_cast<tcflag_t>(~(PARENB | CSTOPB | CSIZE));
    settings.c_cflag |= static_cast<tcflag_t>(CS8 | CLOCAL | CREAD);
    settings.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;

    if (tcsetattr(serial_fd_, TCSANOW, &settings) != 0) {
      RCLCPP_ERROR(get_logger(), "tcsetattr failed: %s", std::strerror(errno));
      close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }

    RCLCPP_INFO(get_logger(), "Serial ready on %s (115200 8N1, nonblocking)", device_.c_str());
    return true;
  }

  bool writeFrame(const std::vector<std::uint8_t> & frame)
  {
    if (serial_fd_ < 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Not sending command: serial device is not configured");
      return false;
    }

    std::lock_guard<std::mutex> lock(write_mutex_);
    std::size_t written = 0;
    while (written < frame.size()) {
      const auto result = write(
        serial_fd_, frame.data() + written, frame.size() - written);
      if (result < 0 && errno == EINTR) {
        continue;
      }
      if (result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        pollfd descriptor{serial_fd_, POLLOUT, 0};
        const int ready = poll(&descriptor, 1, 100);
        if (ready > 0) {
          continue;
        }
        if (ready < 0 && errno == EINTR) {
          continue;
        }
        RCLCPP_ERROR(get_logger(), "Timed out waiting to write serial frame");
        return false;
      }
      if (result <= 0) {
        RCLCPP_ERROR(get_logger(), "Serial write failed: %s", std::strerror(errno));
        return false;
      }
      written += static_cast<std::size_t>(result);
    }
    // 只有真正的二进制帧才进抓包：writeText 发的是裸文本，不是 AA 55 开头，
    // 按 frame[2] 当 CMD 记录会在 /serial 里多出一条非法命令（0x76='v'）。
    if (frame.size() >= 6 && frame[0] == track_robot::kFrameStart1 &&
      frame[1] == track_robot::kFrameStart2)
    {
      traceFrame('T', frame[2], frame.data() + 4, frame[3]);
    }
    return true;
  }

  // 文本通道：下位机 UART_4 上未被帧状态机消费的字节会进 cmd_exec，
  // 支持 v<speed> 发车、x/s 停车（等同板载按键启动）。
  bool writeText(const std::string & text)
  {
    return writeFrame(std::vector<std::uint8_t>(text.begin(), text.end()));
  }

  using Clock = std::chrono::steady_clock;

  // capture_cv 已把控制律算完：data = [valid(0/1), steer(±100)]
  void updateSteer(const std_msgs::msg::Float32MultiArray::SharedPtr message)
  {
    if (message->data.size() != 2 ||
      (message->data[0] != 0.0F && message->data[0] != 1.0F))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring malformed /track/steer_cmd message");
      return;
    }
    steer_valid_ = message->data[0] == 1.0F;
    latest_steer_ = message->data[1];
    const auto now = Clock::now().time_since_epoch();
    latest_steer_time_ns_ =
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
  }

  void sendSteer()
  {
    // final_stop_：最终停车已锁定，偏差帧永久压住（要重启才解除）
    // stop_pending_：黄线停车的 5 帧 0x02 正在发（约 150ms），期间暂停偏差帧，发完立刻恢复
    if (!link_ready_ || final_stop_ || stop_pending_) {
      return;
    }

    const auto updated_at_ns = latest_steer_time_ns_.load();
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      Clock::now().time_since_epoch()).count();
    // 视觉失效：有效位置 0，或数据超过 200ms 没更新。
    // 不能什么都不发：下位机会保持上一条转向指令，车沿旧角度一直拐，这里统一回中位。
    const bool stale = updated_at_ns != 0 && now_ns - updated_at_ns > 200000000LL;
    if (!steer_valid_ || stale) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Steer command invalid (%s); holding centered steering (0)",
        !steer_valid_ ? "vision invalid" : "data stale >200ms");
      writeSteering(0.0F);
      return;
    }

    const auto deviation = static_cast<float>(std::clamp(
      static_cast<double>(latest_steer_.load()), -100.0, 100.0));
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000, "steer=%+0.1f", static_cast<double>(deviation));
    writeSteering(deviation);
  }

  void writeSteering(float deviation)
  {
    steer_sent_ = static_cast<double>(deviation);
    writeFrame(track_robot::makeFloatFrame(track_robot::kCmdSteering, deviation));
  }

  void sendAction(const std_msgs::msg::UInt8::SharedPtr message)
  {
    const auto command = message->data;
    if (command == track_robot::kCmdHandshake) {
      // 上位机手动握手：立刻发一次（同时清掉"已经连上"的假设，等车回 0x81）
      next_heartbeat_at_ = Clock::now() + kHeartbeatInterval;
      ++handshake_attempts_;
      writeFrame(track_robot::makeFrame(track_robot::kCmdHandshake));
      RCLCPP_INFO(get_logger(), "Manual handshake requested by upper computer");
      return;
    }
    if (command == track_robot::kCmdFinalStop) {
      // 最终停车（赛道到头）：锁存 + 立刻发一帧，之后由 sendFinalStop 定时重发。
      // 这里不看 link_ready_：车到头的场景下链路状态不可信，命令必须发出去。
      if (final_stop_) {
        return;
      }
      final_stop_ = true;
      // 黄线停车那套（0x02 连发 5 帧）立刻让位，别和 0x03 抢串口
      stop_pending_ = false;
      stop_frames_left_ = 0;
      writeFrame(track_robot::makeFrame(track_robot::kCmdFinalStop));
      RCLCPP_INFO(
        get_logger(),
        "Final stop requested; latching and resending 0x03 until restart");
      return;
    }
    if (command == track_robot::kCmdStartCar) {
      // 发车：下位机只认板载按键或文本 v<speed>，这里走文本通道（默认与按键同速 13）
      if (!link_ready_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Not starting car: handshake is not complete");
        return;
      }
      if (writeText("v13\n")) {
        RCLCPP_INFO(get_logger(), "Start command sent (text v13)");
      }
      return;
    }
    if (command != track_robot::kCmdStop &&
      command != track_robot::kCmdTurnLeft &&
      command != track_robot::kCmdTurnRight)
    {
      RCLCPP_WARN(
        get_logger(),
        "Unsupported action command 0x%02X; use 0x01 handshake, 0x02 stop, 0x03 final stop, "
        "0x07 start, 0x04 left, or 0x05 right",
        command);
      return;
    }
    if (command != track_robot::kCmdStop && !link_ready_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Not sending turn command: handshake is not complete");
      return;
    }
    if (command == track_robot::kCmdStop) {
      // 黄线停车：连发 kStopSendFrames(5) 帧 0x02、每 30ms 一帧；**不等下位机 0x12**，
      // 发完立刻恢复偏差帧。发送这 ~150ms 期间暂停 0x06（不边停边打方向）。
      if (stop_pending_) {
        return;
      }
      stop_pending_ = true;
      stop_frames_left_ = kStopSendFrames - 1;   // 当帧先发第 1 帧，剩下的由 30ms 定时器发
      ++stop_count_;
      writeFrame(track_robot::makeFrame(track_robot::kCmdStop));
      RCLCPP_INFO(
        get_logger(),
        "Stop requested; sending %d stop frames at 30ms (no ack wait), then resume deviation",
        kStopSendFrames);
      return;
    }
    writeFrame(track_robot::makeFrame(command));
  }

  void sendPendingStop()
  {
    // 黄线停车：每 30ms 发一帧 0x02，连发 kStopSendFrames(5) 帧就结束。
    // **不等 0x12**：第 5 帧发完立刻把 stop_pending_ 清掉，下一个 30ms 节拍就开始发偏差帧。
    if (!stop_pending_) {
      return;
    }
    if (stop_frames_left_ <= 0) {
      stop_pending_ = false;
      return;
    }
    writeFrame(track_robot::makeFrame(track_robot::kCmdStop));
    if (--stop_frames_left_ <= 0) {
      stop_pending_ = false;
      RCLCPP_INFO(
        get_logger(),
        "%d stop frames sent (no ack wait); deviation frames resumed",
        kStopSendFrames);
    }
  }

  void sendFinalStop()
  {
    // 最终停车锁存后每 30ms 重发一帧，直到进程重启（下位机不回执，只能靠这个把刹车压住）
    if (final_stop_) {
      writeFrame(track_robot::makeFrame(track_robot::kCmdFinalStop));
    }
  }

  // 双向心跳 + 链路超时（100ms 节拍）：
  //   0x01 每 200ms 周期发送（链路在/不在都发，断链时兼作快速重连握手）；
  //   0x81/0x10/0x11 均刷新 last_frame_time_，1.5s 静默判链路丢失，
  //   丢失后 telemetry.link=0，capture_cv 状态机切 FaultStop 安全停车。
  void maintainLink()
  {
    const auto now = Clock::now();
    if (link_ready_ && has_periodic_telemetry_) {
      // 只有"见过下位机周期帧(0x10/0x11)"才用静默超时判链路：
      // 老固件只回 0x81、不发周期帧，不能因此把链路判掉。
      const auto silent = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_frame_time_).count();
      if (silent > kLinkTimeout.count()) {
        link_ready_ = false;
        has_periodic_telemetry_ = false;
        RCLCPP_WARN(
          get_logger(),
          "No frame from lower controller for %lld ms; link lost, re-handshaking",
          static_cast<long long>(silent));
        publishTelemetry();
      }
    }
    // 周期心跳：链路正常时维持双向存活检测，断链时充当重连握手。
    if (now < next_heartbeat_at_) {
      return;
    }
    next_heartbeat_at_ = now + kHeartbeatInterval;
    if (!link_ready_) {
      ++handshake_attempts_;
    }
    if (writeFrame(track_robot::makeFrame(track_robot::kCmdHandshake)) &&
      !link_ready_ &&
      (handshake_attempts_ == 1 || handshake_attempts_ % 20 == 0))
    {
      RCLCPP_INFO(
        get_logger(), "Sent heartbeat/handshake (#%d), waiting for 0x81",
        handshake_attempts_);
    }
  }

  void publishTelemetry()
  {
    // 最后一项是"距离下位机最后一帧多少毫秒"：链路 OK 但一直没有周期帧时，
    // 上位机能看到静默时间（老固件只回 0x81、不发 0x10/0x11 的情况）。
    long long frame_age_ms = -1;
    if (last_frame_time_ != Clock::time_point{}) {
      frame_age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - last_frame_time_).count();
    }
    std_msgs::msg::Float64MultiArray message;
    message.data = {
      link_ready_ ? 1.0 : 0.0,
      yaw_,
      gyro_z_,
      speed_,
      static_cast<double>(pulse_l_),
      static_cast<double>(pulse_r_),
      steer_sent_,
      static_cast<double>(stop_count_),
      static_cast<double>(frame_age_ms)};
    telemetry_publisher_->publish(message);
  }

  void readerLoop()
  {
    std::uint8_t bytes[256];
    while (reader_running_) {
      pollfd descriptor{serial_fd_, POLLIN, 0};
      const int ready = poll(&descriptor, 1, 100);
      if (ready < 0 && errno == EINTR) {
        continue;
      }
      if (ready < 0) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Serial poll failed: %s", std::strerror(errno));
        continue;
      }
      if (ready == 0) {
        continue;
      }
      if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        RCLCPP_ERROR(get_logger(), "Serial device reported a poll error or disconnect");
        break;
      }
      if ((descriptor.revents & POLLIN) == 0) {
        continue;
      }

      for (;;) {
        const auto count = read(serial_fd_, bytes, sizeof(bytes));
        if (count > 0) {
          frames_.clear();
          parser_.push(bytes, static_cast<std::size_t>(count), frames_);
          for (const auto & frame : frames_) {
            handleFrame(frame);
          }
          continue;
        }
        if (count < 0 && errno == EINTR) {
          continue;
        }
        if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Serial read failed: %s", std::strerror(errno));
        }
        break;
      }
    }
  }

  void handleFrame(const track_robot::Frame & frame)
  {
    last_frame_time_ = Clock::now();
    traceFrame('R', frame.command, frame.payload.data(), frame.payload.size());
    const auto command = frame.command;
    const auto & payload = frame.payload;
    const auto length = payload.size();

    if (command == track_robot::kCmdHandshake && length == 0) {
      // 下位机也可能主动发握手请求：回一份应答（旧固件行为，保留）
      writeFrame(track_robot::makeFrame(track_robot::kCmdHandshakeAck, {0x00}));
      return;
    }

    if (command == track_robot::kCmdHandshakeAck && length == 1) {
      if (payload[0] == 0) {
        if (!link_ready_) {
          link_ready_ = true;
          RCLCPP_INFO(
            get_logger(),
            "Handshake acknowledged by lower controller; control and deviation enabled");
        }
      } else {
        RCLCPP_WARN(
          get_logger(), "Handshake rejected with status %u; will retry",
          static_cast<unsigned int>(payload[0]));
      }
      publishTelemetry();
      return;
    }

    if (command == track_robot::kCmdAttitude && length == 8) {
      yaw_ = track_robot::readFloatLE(payload.data());
      gyro_z_ = track_robot::readFloatLE(payload.data() + 4);
      has_periodic_telemetry_ = true;
      publishTelemetry();
      return;
    }

    if (command == track_robot::kCmdWheel && length == 12) {
      speed_ = track_robot::readFloatLE(payload.data());
      pulse_l_ = track_robot::readInt32LE(payload.data() + 4);
      pulse_r_ = track_robot::readInt32LE(payload.data() + 8);
      has_periodic_telemetry_ = true;
      publishTelemetry();
      return;
    }

    if (command == track_robot::kCmdStopDone && length == 1) {
      // 新逻辑：黄线停车连发 5 帧 0x02 后直接恢复偏差帧，**不等 0x12**。
      // 下位机回执可能晚到/跨事件，这里只记日志，不改停车帧序列。
      if (payload[0] == 0) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Stop done (0x12) received; ignored (fixed %d stop frames, no ack wait)",
          kStopSendFrames);
      } else {
        RCLCPP_WARN(
          get_logger(), "Stop done with status %u (not OK)",
          static_cast<unsigned int>(payload[0]));
      }
      publishTelemetry();
      return;
    }

    // 旧固件：0x8x ACK（0x82 = 停车回执）。新固件用 0x12，这里保留兼容（同样只记日志）。
    if ((command & 0x80) != 0 && length == 1) {
      const auto original_command = static_cast<std::uint8_t>(command & 0x7F);
      if (original_command == track_robot::kCmdStop && payload[0] == 0) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Stop ack (legacy 0x%02X) received; ignored (fixed stop frames, no ack wait)",
          command);
      }
      publishTelemetry();
      return;
    }

    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Ignoring unsupported frame 0x%02X (len=%zu)", command, length);
  }

  std::string device_;
  int serial_fd_{-1};

  // ---- 串口抓包（上位机"串口监视"页用）----
  struct TraceItem {
    std::uint64_t seq;
    std::int64_t ms;
    char dir;
    std::uint8_t cmd;
    std::uint8_t len;
    std::string hex;
  };

  void traceFrame(char dir, std::uint8_t cmd, const std::uint8_t * payload, std::size_t len)
  {
    static const char * kHex = "0123456789ABCDEF";
    TraceItem item;
    item.seq = ++trace_seq_;
    item.ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    item.dir = dir;
    item.cmd = cmd;
    item.len = static_cast<std::uint8_t>(len);
    item.hex.clear();
    item.hex.reserve(len * 3);
    for (std::size_t i = 0; i < len; ++i) {
      if (i != 0) {
        item.hex.push_back(' ');
      }
      item.hex.push_back(kHex[payload[i] >> 4]);
      item.hex.push_back(kHex[payload[i] & 0x0F]);
    }
    std::lock_guard<std::mutex> lock(trace_mutex_);
    trace_.push_back(std::move(item));
    while (trace_.size() > 400) {
      trace_.pop_front();
    }
    trace_dirty_ = true;
  }

  void flushTrace()
  {
    std::string payload;
    {
      std::lock_guard<std::mutex> lock(trace_mutex_);
      if (!trace_dirty_) {
        return;
      }
      char buf[160];
      std::snprintf(
        buf, sizeof(buf), "{\"seq\":%llu,\"frames\":[",
        static_cast<unsigned long long>(trace_seq_));
      payload += buf;
      bool first = true;
      for (const auto & item : trace_) {
        if (!first) {
          payload.push_back(',');
        }
        first = false;
        std::snprintf(
          buf, sizeof(buf),
          "{\"s\":%llu,\"ms\":%lld,\"d\":\"%c\",\"cmd\":%u,\"len\":%u,\"hex\":\"",
          static_cast<unsigned long long>(item.seq),
          static_cast<long long>(item.ms), item.dir,
          static_cast<unsigned>(item.cmd), static_cast<unsigned>(item.len));
        payload += buf;
        payload += item.hex;
        payload += "\"}";
      }
      payload += "]}";
      trace_dirty_ = false;
    }
    const char * tmp = "/dev/shm/track_serial.json.tmp";
    {
      std::ofstream out(tmp, std::ios::trunc);
      if (!out) {
        return;
      }
      out << payload;
    }
    std::rename(tmp, "/dev/shm/track_serial.json");
  }

  std::mutex trace_mutex_;
  std::deque<TraceItem> trace_;
  std::uint64_t trace_seq_{0};
  bool trace_dirty_{false};
  rclcpp::TimerBase::SharedPtr trace_timer_;

  static constexpr auto kHeartbeatInterval = std::chrono::milliseconds(200);
  static constexpr auto kLinkTimeout = std::chrono::milliseconds(1500);
  // 黄线停车：连发帧数（每 30ms 一帧，5 帧 ≈150ms），发完不等待直接恢复偏差帧
  static constexpr int kStopSendFrames = 5;
  int handshake_attempts_{0};
  Clock::time_point next_heartbeat_at_{};
  Clock::time_point last_frame_time_{};
  // true = 黄线停车的 5 帧 0x02 正在发（期间暂停 0x06 偏差帧）
  std::atomic<bool> stop_pending_{false};
  // 最终停车锁存：true 后不再发偏差帧、只对 0x03 定时重发，进程重启才解除
  std::atomic<bool> final_stop_{false};
  int stop_frames_left_{0};   // 还要补发几帧 0x02（当帧已发第 1 帧，定时器线程用）
  std::atomic<bool> reader_running_{false};
  std::atomic<bool> link_ready_{false};
  std::atomic<bool> has_periodic_telemetry_{false};   // 见过 0x10/0x11（新固件的周期帧）
  std::atomic<bool> steer_valid_{false};
  std::atomic<float> latest_steer_{0.0F};
  std::atomic<std::int64_t> latest_steer_time_ns_{0};
  std::mutex write_mutex_;
  std::thread reader_thread_;
  track_robot::FrameParser parser_;
  std::vector<track_robot::Frame> frames_;
  double yaw_{0.0};
  double gyro_z_{0.0};
  double speed_{0.0};
  std::int32_t pulse_l_{0};
  std::int32_t pulse_r_{0};
  double steer_sent_{0.0};
  std::uint32_t stop_count_{0};
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr steer_subscription_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr action_subscription_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr telemetry_publisher_;
  rclcpp::TimerBase::SharedPtr steer_timer_;
  rclcpp::TimerBase::SharedPtr stop_timer_;
  rclcpp::TimerBase::SharedPtr final_stop_timer_;
  rclcpp::TimerBase::SharedPtr link_timer_;
  rclcpp::TimerBase::SharedPtr telemetry_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<SerialBridgeNode>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    std::cerr << "serial_bridge_node: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
