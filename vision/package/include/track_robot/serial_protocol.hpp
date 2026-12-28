#pragma once

#include <cstdint>
#include <cstring>
#include <vector>

namespace track_robot
{

inline constexpr std::uint8_t kFrameStart1 = 0xAA;
inline constexpr std::uint8_t kFrameStart2 = 0x55;
inline constexpr std::uint8_t kFrameEnd = 0x0D;

// 上位机 -> 车
inline constexpr std::uint8_t kCmdHandshake = 0x01;      // 空负载；车立即回 0x81（连发 5 份）
inline constexpr std::uint8_t kCmdStop = 0x02;           // 空负载；上位机连发 5 帧（每 30ms 一帧），不等车回 0x12
inline constexpr std::uint8_t kCmdFinalStop = 0x03;      // 空负载；最终停车（赛道到头），下位机不回复，
                                                        // 上位机锁死持续发送直到重启（m05355：AA 55 03 00 3F 0D）
inline constexpr std::uint8_t kCmdStartCar = 0x07;       // 空负载；发车（桥里转成文本 v<speed>）
inline constexpr std::uint8_t kCmdTurnLeft = 0x04;       // 空负载（旧协议保留，未使用）
inline constexpr std::uint8_t kCmdTurnRight = 0x05;      // 空负载（旧协议保留，未使用）
inline constexpr std::uint8_t kCmdSteering = 0x06;       // float32，±100，正=目标在画面右侧

// 车 -> 上位机
inline constexpr std::uint8_t kCmdHandshakeAck = 0x81;   // 1 字节 status，0=OK
inline constexpr std::uint8_t kCmdAttitude = 0x10;       // float yaw(deg) + float gyro_z(deg/s)
inline constexpr std::uint8_t kCmdWheel = 0x11;          // float speed + int32 pulse_l + int32 pulse_r
inline constexpr std::uint8_t kCmdStopDone = 0x12;       // 1 字节 status，0=OK（刹车已执行完）

inline std::uint8_t crc8(const std::vector<std::uint8_t> & bytes)
{
  std::uint8_t crc = 0;
  for (const auto byte : bytes) {
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80) != 0
        ? static_cast<std::uint8_t>((crc << 1) ^ 0x07)
        : static_cast<std::uint8_t>(crc << 1);
    }
  }
  return crc;
}

inline std::vector<std::uint8_t> makeFrame(
  std::uint8_t command, const std::vector<std::uint8_t> & payload = {})
{
  const auto length = static_cast<std::uint8_t>(payload.size());
  std::vector<std::uint8_t> crc_input{command, length};
  crc_input.insert(crc_input.end(), payload.begin(), payload.end());

  std::vector<std::uint8_t> frame{kFrameStart1, kFrameStart2, command, length};
  frame.insert(frame.end(), payload.begin(), payload.end());
  frame.push_back(crc8(crc_input));
  frame.push_back(kFrameEnd);
  return frame;
}

// float32 小端（与下位机 0x06 循迹偏差一致）
inline std::vector<std::uint8_t> makeFloatFrame(std::uint8_t command, float value)
{
  std::uint32_t raw = 0;
  static_assert(sizeof(float) == sizeof(raw), "float32 required");
  std::memcpy(&raw, &value, sizeof(raw));
  return makeFrame(command, {
    static_cast<std::uint8_t>(raw & 0xFF),
    static_cast<std::uint8_t>((raw >> 8) & 0xFF),
    static_cast<std::uint8_t>((raw >> 16) & 0xFF),
    static_cast<std::uint8_t>((raw >> 24) & 0xFF)});
}

inline float readFloatLE(const std::uint8_t * bytes)
{
  const std::uint32_t raw =
    static_cast<std::uint32_t>(bytes[0]) |
    (static_cast<std::uint32_t>(bytes[1]) << 8) |
    (static_cast<std::uint32_t>(bytes[2]) << 16) |
    (static_cast<std::uint32_t>(bytes[3]) << 24);
  float value = 0.0F;
  std::memcpy(&value, &raw, sizeof(value));
  return value;
}

inline std::int32_t readInt32LE(const std::uint8_t * bytes)
{
  const std::uint32_t raw =
    static_cast<std::uint32_t>(bytes[0]) |
    (static_cast<std::uint32_t>(bytes[1]) << 8) |
    (static_cast<std::uint32_t>(bytes[2]) << 16) |
    (static_cast<std::uint32_t>(bytes[3]) << 24);
  return static_cast<std::int32_t>(raw);
}

// ============================ 收帧解析 ============================
// 协议：AA 55 CMD LEN [payload...] CRC 0D
//   CRC = crc8([CMD, LEN, payload...])，poly 0x07 / init 0
// 坏帧（帧尾/CRC/超长负载）丢 1 字节重新同步；半帧留在缓冲里等后续字节。
struct Frame
{
  std::uint8_t command = 0;
  std::vector<std::uint8_t> payload;
};

class FrameParser
{
public:
  static constexpr std::size_t kMinimumFrameSize = 6;
  static constexpr std::uint8_t kMaximumPayloadSize = 16;
  static constexpr std::size_t kMaxBufferedBytes = 4096;

  void push(const std::uint8_t * data, std::size_t size, std::vector<Frame> & frames)
  {
    buffer_.insert(buffer_.end(), data, data + size);
    if (buffer_.size() > kMaxBufferedBytes) {
      // 串口噪声太多：丢掉旧数据，从当前尾巴重新找帧头
      buffer_.erase(buffer_.begin(), buffer_.end() - kMaxBufferedBytes);
      overflowed_ += 1;
    }
    parse(frames);
  }

  void clear() { buffer_.clear(); }
  std::size_t buffered() const { return buffer_.size(); }
  std::uint32_t crc_errors() const { return crc_errors_; }
  std::uint32_t framing_errors() const { return framing_errors_; }
  std::uint32_t overflowed() const { return overflowed_; }

private:
  void parse(std::vector<Frame> & frames)
  {
    while (buffer_.size() >= kMinimumFrameSize) {
      if (buffer_[0] != kFrameStart1 || buffer_[1] != kFrameStart2) {
        buffer_.erase(buffer_.begin());
        continue;
      }
      const std::uint8_t payload_length = buffer_[3];
      if (payload_length > kMaximumPayloadSize) {
        buffer_.erase(buffer_.begin());
        framing_errors_ += 1;
        continue;
      }
      const std::size_t frame_size = kMinimumFrameSize + payload_length;
      if (buffer_.size() < frame_size) {
        break;   // 半帧：等更多字节
      }
      if (buffer_[frame_size - 1] != kFrameEnd) {
        buffer_.erase(buffer_.begin());
        framing_errors_ += 1;
        continue;
      }
      std::vector<std::uint8_t> crc_input(
        buffer_.begin() + 2, buffer_.begin() + frame_size - 2);
      if (crc8(crc_input) != buffer_[frame_size - 2]) {
        buffer_.erase(buffer_.begin());
        crc_errors_ += 1;
        continue;
      }
      Frame frame;
      frame.command = buffer_[2];
      frame.payload.assign(
        buffer_.begin() + 4, buffer_.begin() + frame_size - 2);
      frames.push_back(std::move(frame));
      buffer_.erase(buffer_.begin(), buffer_.begin() + frame_size);
    }
  }

  std::vector<std::uint8_t> buffer_;
  std::uint32_t crc_errors_{0};
  std::uint32_t framing_errors_{0};
  std::uint32_t overflowed_{0};
};

}  // namespace track_robot
