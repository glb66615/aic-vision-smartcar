#pragma once
// ipm_map.hpp — 逆透视（鸟瞰）映射表
//
// 标定点只在 /calib（或 calib.json 读回）时变，所以把画布上每个像素对应的原图坐标
// 和双线性权重一次性算好、存成整数表，每帧只跑一个朴素循环取像素：
//
//   自写整数双线性     2.28 ms/帧  (29.6 ns/px)   <- 现在
//   cv::remap 双线性   5.34 ms/帧  (69.5 ns/px)   <- 改造前
//
// 差的这 3 ms 不是"查表"本身的成本：OpenCV 4.6 的 remap 在 Cortex-A53 上没有
// CV_16SC2 三通道的 NEON 特化，通用路径的模板分派 + saturate_cast 比"取 4 个点
// 加权平均"这件正经事还贵。表语义完全一样，所以不再留 remap 兼容路径。
//
// 由 capture_cv.cpp 独占 TU：gcs_control.hpp 也包含它，只能 inline / constexpr。

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace gcs {

// 标定落盘：板子断电重启后自动恢复，否则每次上电都要重发 /calib
constexpr const char* kCalibFilePath = "/home/orangepi/code/calib.json";

struct IpmState {
    bool enable = false;
    // 出厂默认 = 2026-11-18 摄像头位置下的标定（远左/远右/近左/近右 → 52,0 / 267,0 / 52,239 / 267,239）。
    // 运行时以 calib.json 为准；这里只是 calib.json 丢失时的兜底，两个值必须同步改。
    int src[8] = {91, 142, 223, 138, 11, 204, 310, 199};  // 原图坐标 x1,y1..x4,y4
    int dst[8] = {52, 0, 267, 0, 52, 239, 267, 239};      // 俯视画布坐标（320x240）
    cv::Mat H;                                          // 原图 -> 俯视
    // 查找表：重建时整体替换，apply 期间靠 Mat 引用计数保活旧表
    cv::Mat src_xy;    // CV_16SC2：每个画布像素对应的原图整数坐标 (x0, y0)
    cv::Mat src_w;     // CV_8UC2：双线性权重 (wx, wy)，0..255
    cv::Mat src_ok;    // CV_8UC1：1 = 该画布像素落在原图内（否则填黑）
    // 乒乓输出缓冲：相机下一帧可能原地覆盖上传进来的那块内存，
    // 所以永远写到"不是输入"的那块，避免原地重采样。
    cv::Mat out_buf[2];
    int width = 0;     // 查找表对应的画布尺寸
    int height = 0;
};

inline std::mutex ipm_mutex;
inline IpmState ipm;

// 标定四个点必须落在 320x240 画布内：写坏一次会被落盘，重启后一直错。
inline bool ipm_points_in_range(const int (&pts)[8]) {
    for (int i = 0; i < 4; ++i) {
        const int x = pts[2 * i];
        const int y = pts[2 * i + 1];
        if (x < 0 || x > 319 || y < 0 || y > 239) return false;
    }
    return true;
}

inline bool ipm_build_h(const int (&src)[8], const int (&dst)[8], cv::Mat& out) {
    cv::Point2f src_pts[4];
    cv::Point2f dst_pts[4];
    for (int i = 0; i < 4; ++i) {
        src_pts[i] = cv::Point2f(static_cast<float>(src[2 * i]), static_cast<float>(src[2 * i + 1]));
        dst_pts[i] = cv::Point2f(static_cast<float>(dst[2 * i]), static_cast<float>(dst[2 * i + 1]));
    }
    try {
        out = cv::getPerspectiveTransform(src_pts, dst_pts);
    } catch (const cv::Exception&) {
        return false;
    }
    return !out.empty() && cv::checkRange(out);
}

// 依 ipm.H 重建查找表。调用方需持有 ipm_mutex。
// 表为空（没标定或画布尺寸未知）时返回 false，调用方退回不做逆透视。
inline bool ipm_build_maps_locked() {
    ipm.src_xy.release();
    ipm.src_w.release();
    ipm.src_ok.release();
    if (ipm.H.empty() || ipm.width < 2 || ipm.height < 2) return false;

    cv::Mat h_inv;
    if (!cv::invert(ipm.H, h_inv)) return false;   // 四点共线时逆矩阵不可用

    const int w = ipm.width;
    const int h = ipm.height;
    const size_t count = static_cast<size_t>(w) * static_cast<size_t>(h);

    // 画布像素坐标 -> 原图浮点坐标：整体做一次透视变换，之后每帧只查表
    std::vector<cv::Point2f> canvas(count);
    for (int y = 0; y < h; ++y) {
        cv::Point2f* row = canvas.data() + static_cast<size_t>(y) * static_cast<size_t>(w);
        for (int x = 0; x < w; ++x) row[x] = cv::Point2f(static_cast<float>(x), static_cast<float>(y));
    }
    std::vector<cv::Point2f> mapped;
    cv::perspectiveTransform(canvas, mapped, h_inv);

    ipm.src_xy.create(h, w, CV_16SC2);
    ipm.src_w.create(h, w, CV_8UC2);
    ipm.src_ok.create(h, w, CV_8UC1);
    for (int y = 0; y < h; ++y) {
        cv::Vec2s* xy = ipm.src_xy.ptr<cv::Vec2s>(y);
        cv::Vec2b* wt = ipm.src_w.ptr<cv::Vec2b>(y);
        uchar* ok = ipm.src_ok.ptr<uchar>(y);
        const cv::Point2f* row = mapped.data() + static_cast<size_t>(y) * static_cast<size_t>(w);
        for (int x = 0; x < w; ++x) {
            const float sx = row[x].x;
            const float sy = row[x].y;
            ok[x] = (sx >= 0.0f && sy >= 0.0f && sx <= static_cast<float>(w - 1) &&
                     sy <= static_cast<float>(h - 1)) ? 1 : 0;
            const float fx = std::min(std::max(sx, 0.0f), static_cast<float>(w - 1));
            const float fy = std::min(std::max(sy, 0.0f), static_cast<float>(h - 1));
            int x0 = static_cast<int>(fx);
            int y0 = static_cast<int>(fy);
            int wx = static_cast<int>((fx - static_cast<float>(x0)) * 256.0f);
            int wy = static_cast<int>((fy - static_cast<float>(y0)) * 256.0f);
            // 贴住最后一行/列时把基准点退一格、权重拉满：整权重取最后一个像素，
            // 既不留黑边，也不会让 apply 里的 x0+1 / y0+1 越界
            if (x0 > w - 2) { x0 = w - 2; wx = 255; }
            if (y0 > h - 2) { y0 = h - 2; wy = 255; }
            xy[x] = cv::Vec2s(static_cast<short>(x0), static_cast<short>(y0));
            wt[x] = cv::Vec2b(static_cast<uchar>(wx), static_cast<uchar>(wy));
        }
    }
    return !ipm.src_xy.empty();
}

// 画布尺寸由调用方（capture_cv）告知；尺寸变化时表要重算。
inline void ipm_set_size(int width, int height) {
    std::lock_guard<std::mutex> lock(ipm_mutex);
    if (ipm.width == width && ipm.height == height) return;
    ipm.width = width;
    ipm.height = height;
    ipm.out_buf[0].release();
    ipm.out_buf[1].release();
    ipm_build_maps_locked();
}

inline void ipm_save_locked() {     // 调用方需持有 ipm_mutex
    std::ofstream file(kCalibFilePath, std::ios::trunc);
    if (!file) return;
    file << "enable " << (ipm.enable ? 1 : 0) << "\nsrc";
    for (int i = 0; i < 8; ++i) file << ' ' << ipm.src[i];
    file << "\ndst";
    for (int i = 0; i < 8; ++i) file << ' ' << ipm.dst[i];
    file << '\n';
}

inline void ipm_load_from_disk() {
    std::ifstream file(kCalibFilePath);
    if (!file) return;
    std::string key;
    int enable = 0;
    int src[8] = {0};
    int dst[8] = {0};
    bool got_src = false;
    bool got_dst = false;
    while (file >> key) {
        if (key == "enable") {
            file >> enable;
        } else if (key == "src") {
            got_src = true;
            for (int i = 0; i < 8; ++i) file >> src[i];
        } else if (key == "dst") {
            got_dst = true;
            for (int i = 0; i < 8; ++i) file >> dst[i];
        }
    }
    if (!got_src || !got_dst) return;
    if (!ipm_points_in_range(src) || !ipm_points_in_range(dst)) return;
    cv::Mat homography;
    if (!ipm_build_h(src, dst, homography)) return;
    std::lock_guard<std::mutex> lock(ipm_mutex);
    ipm.H = homography;
    std::memcpy(ipm.src, src, sizeof(src));
    std::memcpy(ipm.dst, dst, sizeof(dst));
    ipm.enable = (enable != 0);
    ipm_build_maps_locked();
}

inline bool ipm_copy_h(cv::Mat& out) {
    std::lock_guard<std::mutex> lock(ipm_mutex);
    if (!ipm.enable || ipm.H.empty()) return false;
    out = ipm.H;
    return true;
}

// 把标定用的源四边形抄出去（8 个 int：左上x,y 右上x,y 左下x,y 右下x,y，和 dst 一一对应）
// 用途：红区/贴纸的着地点如果落在画面最下沿，会跑到标定四边形**下面**，
// 那里没有可信的地面坐标。调用方拿这四个点把着地点夹回标定区下边界。
inline bool ipm_copy_src(int out[8]) {
    std::lock_guard<std::mutex> lock(ipm_mutex);
    if (!ipm.enable || ipm.H.empty()) return false;
    std::memcpy(out, ipm.src, sizeof(ipm.src));
    return true;
}

// 每帧调用：查表重采样（整数双线性）。返回 false 表示没开逆透视或表还没建好，
// 调用方保持原图。dst 指向模块自有的乒乓缓冲，调用方只在下一帧前使用它。
inline bool ipm_apply(const cv::Mat& src, cv::Mat& dst) {
    if (src.empty() || src.type() != CV_8UC3) return false;
    cv::Mat xy;
    cv::Mat wt;
    cv::Mat ok;
    cv::Mat* out = nullptr;
    {
        std::lock_guard<std::mutex> lock(ipm_mutex);
        if (!ipm.enable || ipm.src_xy.empty() || src.cols != ipm.width || src.rows != ipm.height) {
            return false;
        }
        xy = ipm.src_xy;   // 共享数据即可：重建时旧表由引用计数保活
        wt = ipm.src_w;
        ok = ipm.src_ok;
        // 绝不写自己和输入重叠的那块：相机下一帧会原地覆盖它，原地重采样既错又慢
        out = (!ipm.out_buf[0].empty() && ipm.out_buf[0].data == src.data) ? &ipm.out_buf[1]
                                                                          : &ipm.out_buf[0];
        if (out->rows != src.rows || out->cols != src.cols) {
            out->create(src.rows, src.cols, CV_8UC3);
        }
    }

    const int w = src.cols;
    const int h = src.rows;
    // 行首指针先排好：内层只剩下标加法，省掉每像素一次 64 位乘法
    std::vector<const uchar*> rows(static_cast<size_t>(h));
    for (int y = 0; y < h; ++y) rows[static_cast<size_t>(y)] = src.ptr<uchar>(y);
    for (int y = 0; y < h; ++y) {
        const cv::Vec2s* xy_row = xy.ptr<cv::Vec2s>(y);
        const cv::Vec2b* wt_row = wt.ptr<cv::Vec2b>(y);
        const uchar* ok_row = ok.ptr<uchar>(y);
        uchar* d = out->ptr<uchar>(y);
        for (int x = 0; x < w; ++x, d += 3) {
            if (!ok_row[x]) {          // 标定四边形以外：填黑（和原来的黑三角一致）
                d[0] = d[1] = d[2] = 0;
                continue;
            }
            const int x0 = xy_row[x][0];
            const int y0 = xy_row[x][1];
            const uchar* p00 = rows[static_cast<size_t>(y0)] + x0 * 3;
            const uchar* p01 = p00 + 3;                                   // x0+1
            const uchar* p10 = rows[static_cast<size_t>(y0) + 1] + x0 * 3;  // y0+1
            const uchar* p11 = p10 + 3;
            const int wx = wt_row[x][0];
            const int wy = wt_row[x][1];
            const int w00 = (256 - wx) * (256 - wy);
            const int w01 = wx * (256 - wy);
            const int w10 = (256 - wx) * wy;
            const int w11 = wx * wy;
            for (int c = 0; c < 3; ++c) {
                // 权重和恒为 65536，右移 16 位即还原（最大值 255*65536 不会溢出 int）
                d[c] = static_cast<uchar>(
                    (w00 * p00[c] + w01 * p01[c] + w10 * p10[c] + w11 * p11[c]) >> 16);
            }
        }
    }
    dst = *out;
    return true;
}

}  // namespace gcs
