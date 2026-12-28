#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>

class DatasetCaptureNode : public rclcpp::Node
{
public:
  DatasetCaptureNode()
  : Node("dataset_capture")
  {
    const auto camera_index = declare_parameter<int>("camera_index", 1);
    const auto camera_device = declare_parameter<std::string>("camera_device", "");
    output_dir_ = declare_parameter<std::string>(
      "output_dir", "/home/orangepi/code/dataset_images");
    const std::int64_t interval_ms = declare_parameter<int>("interval_ms", 100);

    if (interval_ms <= 0) {
      throw std::invalid_argument("interval_ms must be positive");
    }

    std::filesystem::create_directories(output_dir_);

    const bool opened = camera_device.empty()
      ? capture_.open(camera_index, cv::CAP_V4L2)
      : capture_.open(camera_device, cv::CAP_V4L2);
    if (!opened || !capture_.isOpened()) {
      throw std::runtime_error(
              "cannot open camera; check camera_index/camera_device and device permissions");
    }

    timer_ = create_wall_timer(
      std::chrono::milliseconds(interval_ms),
      std::bind(&DatasetCaptureNode::captureFrame, this));

    RCLCPP_INFO(
      get_logger(), "Saving unmodified camera frames to %s every %lld ms",
      output_dir_.c_str(), static_cast<long long>(interval_ms));
  }

private:
  void captureFrame()
  {
    cv::Mat frame;
    if (!capture_.read(frame) || frame.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Camera returned an empty frame");
      return;
    }

    const auto now = std::chrono::system_clock::now();
    const auto timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
      now.time_since_epoch()).count();
    std::ostringstream filename;
    filename << "frame_" << timestamp_us << "_" << std::setw(8) << std::setfill('0')
             << frame_count_++ << ".png";
    const auto path = std::filesystem::path(output_dir_) / filename.str();

    try {
      if (!cv::imwrite(path.string(), frame, {cv::IMWRITE_PNG_COMPRESSION, 1})) {
        RCLCPP_ERROR(get_logger(), "Failed to write image: %s", path.c_str());
        rclcpp::shutdown();
        return;
      }
    } catch (const cv::Exception & error) {
      RCLCPP_ERROR(
        get_logger(), "Failed to write image %s: %s", path.c_str(), error.what());
      rclcpp::shutdown();
      return;
    }

    if (frame_count_ == 1 || frame_count_ % 100 == 0) {
      RCLCPP_INFO(
        get_logger(), "Saved %zu images; latest: %s",
        frame_count_, path.c_str());
    }
  }

  std::string output_dir_;
  std::size_t frame_count_{0};
  cv::VideoCapture capture_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<DatasetCaptureNode>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    std::cerr << "dataset_capture_node: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
