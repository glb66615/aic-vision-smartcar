// 黄线检测（传统视觉，不依赖 ONNX 模型）：在指定行带内用 HSV 阈值找黄色线。
#pragma once

#include <algorithm>
#include <cmath>
#include <opencv2/opencv.hpp>

namespace yellow_line {

// OpenCV 的 H 范围是 0-180，黄色大约落在 18-38
constexpr int kHueMin = 18;
constexpr int kHueMax = 38;
constexpr int kSatMin = 80;
constexpr int kValMin = 80;
constexpr int kMinArea = 60;   // 低于该像素数视为没有黄线

struct Result {
    bool valid = false;
    cv::Rect box;        // 原图坐标系
    int area = 0;        // 黄色像素数
};

// 在 frame_bgr 的 [y0, y1) 行（原图坐标，左闭右开）里找黄线，返回原图坐标下的包围框。
// 搜索窗口取"相机裁剪线以下到画面底部"：不套道路掩码、不依赖逆透视标定，
// 换标定就不会再把停车线挤出窗口。
inline Result detect(const cv::Mat& frame_bgr, int y0, int y1) {
    Result result;
    if (frame_bgr.empty() || frame_bgr.type() != CV_8UC3) return result;
    y0 = std::clamp(y0, 0, frame_bgr.rows);
    y1 = std::clamp(y1, y0, frame_bgr.rows);
    if (y1 == y0) return result;

    const cv::Mat roi = frame_bgr(cv::Rect(0, y0, frame_bgr.cols, y1 - y0));
    cv::Mat hsv, yellow_mask;
    cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(kHueMin, kSatMin, kValMin), cv::Scalar(kHueMax, 255, 255),
                yellow_mask);

    // 黄线在画面里只有 2~3 行厚，还被压缩噪声和反光断成几截：
    // 闭运算用横条(15x3)把同一行的碎片连成整条，开运算用细条(3x1)只剔孤立噪点。
    // （实测 CLOSE(5x5)+OPEN(3x3) 会把 340px 的黄线压到 18px，低于 kMinArea 检不出）
    cv::morphologyEx(yellow_mask, yellow_mask, cv::MORPH_CLOSE,
                     cv::getStructuringElement(cv::MORPH_RECT, cv::Size(15, 3)));
    cv::morphologyEx(yellow_mask, yellow_mask, cv::MORPH_OPEN,
                     cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 1)));

    cv::Mat labels, stats, centroids;
    const int count = cv::connectedComponentsWithStats(
        yellow_mask, labels, stats, centroids, 8, CV_32S);
    int best = 0;
    int best_area = 0;
    for (int i = 1; i < count; ++i) {
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        if (area > best_area) { best_area = area; best = i; }
    }
    if (best == 0 || best_area < kMinArea) return result;

    result.box = cv::Rect(
        stats.at<int>(best, cv::CC_STAT_LEFT), stats.at<int>(best, cv::CC_STAT_TOP) + y0,
        stats.at<int>(best, cv::CC_STAT_WIDTH), stats.at<int>(best, cv::CC_STAT_HEIGHT));
    result.area = best_area;
    result.valid = true;
    return result;
}

}  // namespace yellow_line
