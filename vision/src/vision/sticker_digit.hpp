// 数字贴纸：矫正 + CNN 分类 + 多帧投票（板端，ncnn）
//
// 三段职责，全部由 YOLO 检测线程内部调用，主循环不感知：
//   1) Rectifier  —— 把 YOLO 给的数字牌框，按圆/椭圆拟合矫正成 64x64（对齐训练集口径）
//                    移植自 PC 上的 CNN_digit_circle_rectify.py，参数一模一样
//   2) DigitCls   —— ncnn 跑 32x32 分类，输出 1~8 与 softmax 概率
//   3) DigitVoter —— 按"位置槽位"累积多帧，单帧 τ=0.60 接受即判定（现场要求"看到就锁"）
//
// 输入约定的关键点（搞反精度直接崩，见 deploy_orangepi.md §4）：
//   BGR -> resize(32,32,INTER_AREA) -> RGB -> /255 -> (x-mean)/std，mean/std 用训练集统计值
#pragma once

#include <net.h>
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

// 数字 = 8 类还是 32 类的处理全在这里（纯函数，可单独单元测试）
#include "vision/digit_marginalize.hpp"

namespace digit {

// ---------------------------------------------------------------- 0) 在线开关
// v3.2（2026-11-27）：两个现场可调的开关。用函数内 static 而不是全局变量，
// 这样只需要包含本头文件就能读写，不用往 worker / scanner 里穿参数。
//   色相归一化：把"有颜色"的像素色相统一到训练分布的蓝(H=115)，白字(S<60)不动。
//     蓝底贴纸是空操作（H 本来就是 115）→ 零损失；换底色实测 30~48% → 95%。
//     依据：_sticker_final.py（真实模型 + 400 张真实样本）。
//   字形占比下限：矫正后圆盘内"亮且低饱和"像素的占比低于它，判"有牌但没字"。
inline std::atomic<bool>& hue_norm_enabled()
{
    static std::atomic<bool> v{true};
    return v;
}
// 色相无关的"蓝圆"门限（默认关）。打开后 Rectifier 找的是"任意鲜艳颜色的圆"，
// 而不是只找蓝色 —— 否则黄色底的牌虽然被检测层放行了，却会卡在矫正这一步
// （Rectifier 有自己的蓝门限 inRange((95,50,20),(145,255,255))）。
// 必须和检测层的 sticker_hue_agnostic 同一个开关，两边一起切。
inline std::atomic<bool>& hue_agnostic_enabled()
{
    static std::atomic<bool> v{false};
    return v;
}
// 色相无关模式下**允许**的色相范围（v3.2 是直接放开 [0,180]）。
// 2026-11-29 PC 实测（_hue_agnostic_eval.py，合成样本 + 复刻 hsv_targets 判定）：
//   H[0,180]  → 锥桶(H≈12，带白色反光带) 会被当成贴纸 → 压锥桶 +10s/次
//   H[26,160] → 8 种底色的牌仍检出 7 种（只丢红底），锥桶/红区/地垫 全部不误检
// 注：红区不是被形状挡住的（矩形 fill≈1、长短轴比 2.3 都合格），而是被
//     "椭圆内必须有白字" 挡掉的；锥桶恰恰有白带，所以必须靠色相排除。
inline int& agnostic_h_lo_ref()
{
    static int v = 26;      // 排除橙红 H[0,25]（锥桶 H≈10~25）
    return v;
}
// 2026-12-01：预处理二选一。**必须和训练端一致**（train_digit_cls.PREPROC_MODE）。
//   preproc_lab = true  → Lab 三通道 CLAHE（新模型 D 用这个）
//   preproc_lab = false → 老做法：色相归一化（只对白字有效）
// 顺序也改了：**先缩到 32×32 再预处理**，和训练端一致（训练时 CLAHE 就跑在 32×32 上）。
inline std::atomic<bool>& preproc_lab_enabled()
{
    static std::atomic<bool> v{true};
    return v;
}
// 圆内"有字形"的门限：max(std_V, 0.8*std_S)。
// 实测真实 64×64 裁剪最小 17.7 / P1 21.7 / 中位 37.9，空白牌接近 0 → 取 12。
inline float& glyph_contrast_min_ref()
{
    static float v = 12.0f;
    return v;
}
inline int& agnostic_h_hi_ref()
{
    static int v = 160;     // 排除红 H[161,180]
    return v;
}

// ---------------- TTA（测试时增强）2026-12-02 ----------------
// 同一张 32×32 的裁剪做 4 个轻微变体各推一次，和原图一起平均 8 类概率。
// 实测（val 139，PC 模拟）：top-1 0.8705 -> 0.9065，且判定率不掉。
//
// **为什么必须能关**：TTA 是 5 倍推理量，第一次上板要先确认不影响实时性。
// 当前默认开启（enable=1，2026-12-02 起），现场可用 /set?digit_tta_enable=0 关闭。
inline std::atomic<bool>& tta_enable_ref()
{
    static std::atomic<bool> v{false};
    return v;
}
// 只在"不确定"的帧上做 TTA：base 概率落在这个区间才补 4 次。
// 太低（<0.40）说明图本身就糊，TTA 救不回来，白花算力；
// 太高（>0.85）说明已经很确定，也不必要。
inline std::atomic<float>& tta_lo_ref()
{
    static std::atomic<float> v{0.40f};
    return v;
}
inline std::atomic<float>& tta_hi_ref()
{
    static std::atomic<float> v{0.85f};
    return v;
}
// 投票器的单帧接受阈值。原来写死 0.60；
// TTA 平均会把概率分布压平（5 个变体不一致时均值低于单次），
// 所以开 TTA 时要同步把阈值降到 ~0.45，否则判定率反而下降（实测 92.1% -> 87.8%）。
inline std::atomic<float>& accept_prob_ref()
{
    static std::atomic<float> v{0.60f};
    return v;
}


// 训练分布的底色色相（俯视图蓝盘实测 H 中位 115~119，取 115）
constexpr int kTrainHue = 115;
// 矫正后圆盘半径：kRectSize/2 = 32，rectify 的 margin 1.05 → 实际 ≈30，取 29 保守
constexpr int kDiscRadius = 29;

// 训练集统计量（来自 digit_cls.pt，RGB 顺序）
constexpr float kMeanR = 0.3968556523323059f;
constexpr float kMeanG = 0.40138477087020874f;
constexpr float kMeanB = 0.5048351287841797f;
constexpr float kStdR = 0.23529121279716492f;
constexpr float kStdG = 0.23326772451400757f;
constexpr float kStdB = 0.17796118557453156f;

constexpr int kRectSize = 64;      // 矫正输出尺寸（训练集就是这个）
constexpr int kClsSize = 32;       // 网络输入
constexpr float kRectMargin = 1.05f;
// kClassCount(8) / kOrientCount(4) 定义在 vision/digit_marginalize.hpp 里，
// 因为那段"32 类 -> 8 类"的合并逻辑要用到，而且它要在 PC 上单独单元测试。

// ---------------------------------------------------------------- 1) 矫正
class Rectifier {
public:
    // 成功返回 true 并填 out64（64x64 BGR）；失败返回 false，why 带原因（打日志用）。
    // center 回传蓝圆拟合的圆心（与输入 bgr 同一坐标系）——俯视图上它就是贴纸中心，
    // 比"检测框中心/底边"都准，决策层拿它当瞄准点。
    static bool rectify(const cv::Mat& bgr, cv::Mat& out64, std::string* why = nullptr,
                        cv::Point2f* center = nullptr)
    {
        if (bgr.empty() || bgr.cols < 8 || bgr.rows < 8) {
            set(why, "tiny");
            return false;
        }
        cv::Mat hsv;
        cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
        cv::Mat mask;
        // 默认只认蓝色（和训练集一致）；sticker_hue_agnostic=1 时认"除橙红以外的
        // 任意鲜艳颜色"，这样黄/绿/青/紫底的牌也能找到"圆盘"，后面靠色相归一化
        // 把它拉回蓝色。**不放开橙红**是为了不把锥桶(H≈12)和红区(H≈0)捞进来。
        if (hue_agnostic_enabled().load()) {
            cv::inRange(hsv, cv::Scalar(agnostic_h_lo_ref(), 50, 20),
                        cv::Scalar(agnostic_h_hi_ref(), 255, 255), mask);
        } else {
            cv::inRange(hsv, cv::Scalar(95, 50, 20), cv::Scalar(145, 255, 255), mask);
        }
        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        if (contours.empty()) {
            set(why, "no_contour");
            return false;
        }
        auto best = std::max_element(contours.begin(), contours.end(),
                                     [](const auto& a, const auto& b) {
                                         return cv::contourArea(a) < cv::contourArea(b);
                                     });
        if (cv::contourArea(*best) < 30.0) {
            set(why, "too_small");
            return false;
        }
        // 贴边说明圆圈被裁掉了，拟合会不准
        const cv::Rect bb = cv::boundingRect(*best);
        if (bb.x <= 1 || bb.y <= 1 || bb.x + bb.width >= bgr.cols - 1 ||
            bb.y + bb.height >= bgr.rows - 1) {
            set(why, "clipped");
            return false;
        }
        if (best->size() < 5) {
            set(why, "few_points");
            return false;
        }
        cv::RotatedRect ell;
        try {
            ell = cv::fitEllipse(*best);
        } catch (const cv::Exception&) {
            set(why, "fit_fail");
            return false;
        }
        const double MA = ell.size.width;    // 对应 Python 的 MA
        const double ma = ell.size.height;   // 对应 Python 的 ma
        if (std::min(MA, ma) < 8.0) {
            set(why, "tiny_axis");
            return false;
        }
        if (std::max(MA, ma) / std::max(std::min(MA, ma), 1e-6) > 10.0) {
            set(why, "too_elongated");
            return false;
        }

        // A = scale × rot（和 Python 完全同样的构造）
        const double a = ell.angle * CV_PI / 180.0;
        const double ca = std::cos(a), sa = std::sin(a);
        const double S = static_cast<double>(kRectSize);
        const double sx = S / (MA * kRectMargin);
        const double sy = S / (ma * kRectMargin);
        // rot = [[ca, sa], [-sa, ca]]
        cv::Matx22d rot(ca, sa, -sa, ca);
        cv::Matx22d scale(sx, 0.0, 0.0, sy);
        const cv::Matx22d A = scale * rot;
        const cv::Vec2d c(ell.center.x, ell.center.y);
        const cv::Vec2d t(S / 2.0, S / 2.0);
        const cv::Vec2d shift = t - A * c;

        cv::Mat M = (cv::Mat_<double>(2, 3) << A(0, 0), A(0, 1), shift[0],
                                             A(1, 0), A(1, 1), shift[1]);
        cv::warpAffine(bgr, out64, M, cv::Size(kRectSize, kRectSize),
                       cv::INTER_CUBIC, cv::BORDER_REPLICATE);
        if (center != nullptr) *center = ell.center;
        return true;
    }

private:
    static void set(std::string* why, const char* msg)
    {
        if (why) *why = msg;
    }
};

// ---------------------------------------------------------------- 2) 分类
class DigitCls {
public:
    // 色相归一化：把"有颜色"的像素(S>60)色相统一改成 kTrainHue，S/V 原样保留。
    // 为什么这么做：模型是在"深蓝盘 + 白字"上训的，换底色（黄/绿/红/青）实测掉到
    // 30~48%；只要把色相拉回来就能精确恢复到 95%，而且纹理/明暗/噪点一点不动。
    // 为什么白字不会被染蓝：白字 S≈20 < 60，压根不进这个分支；而且 HSV 里 S=0 时
    // 色相填任何值都是灰度，数学上也是空操作。实测白字像素最大差 2/255。
    // Lab 三通道 CLAHE（和训练端 train_digit_cls.lab_clahe_one 完全同一套参数）
    static void lab_clahe(const cv::Mat& bgr, cv::Mat& out)
    {
        cv::Mat lab;
        cv::cvtColor(bgr, lab, cv::COLOR_BGR2Lab);
        cv::Ptr<cv::CLAHE> cl = cv::createCLAHE(2.0, cv::Size(8, 8));
        std::vector<cv::Mat> ch;
        cv::split(lab, ch);
        for (int c = 0; c < 3; ++c) cl->apply(ch[c], ch[c]);
        cv::merge(ch, lab);
        cv::cvtColor(lab, out, cv::COLOR_Lab2BGR);
    }

    static void hue_normalize(const cv::Mat& bgr, cv::Mat& out)
    {
        cv::Mat hsv;
        cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
        std::vector<cv::Mat> ch;
        cv::split(hsv, ch);
        ch[0].setTo(cv::Scalar(kTrainHue), ch[1] > 60);   // 只动有颜色的像素
        cv::merge(ch, hsv);
        cv::cvtColor(hsv, out, cv::COLOR_HSV2BGR);
    }

    // 字形存在性（2026-12-01 改）：圆盘内像素亮度/饱和度的离散程度。
    // 原来是"白像素占比"（要求字是白的），但赛题字体颜色会变 —— 黑字/彩字会被
    // 判成"没字形"而丢掉。实测真实裁剪对比度最小 17.7，空白牌接近 0。
    static float glyph_contrast(const cv::Mat& img64)
    {
        if (img64.empty() || img64.cols != kRectSize || img64.rows != kRectSize) return 1e9f;
        cv::Mat disc = cv::Mat::zeros(img64.size(), CV_8U);
        cv::circle(disc, cv::Point(kRectSize / 2, kRectSize / 2), kDiscRadius, cv::Scalar(255),
                   cv::FILLED);
        if (cv::countNonZero(disc) <= 0) return 1e9f;
        cv::Mat hsv;
        cv::cvtColor(img64, hsv, cv::COLOR_BGR2HSV);
        cv::Scalar mean, sd;
        cv::meanStdDev(hsv, mean, sd, disc);
        return static_cast<float>(std::max(sd[2], sd[1] * 0.8));
    }

    bool load(const std::string& param, const std::string& bin, int threads = 1)
    {
        net_.opt.num_threads = threads;      // 文档建议别抢 YOLO 的核，1~2 线程足够
        net_.opt.use_vulkan_compute = false;
        net_.opt.use_fp16_packed = false;
        net_.opt.use_fp16_storage = false;
        net_.opt.use_fp16_arithmetic = false;
        if (net_.load_param(param.c_str()) != 0) return false;
        if (net_.load_model(bin.c_str()) != 0) return false;
        in_name_ = net_.input_names().empty() ? "in0" : net_.input_names()[0];
        out_name_ = net_.output_names().empty() ? "out0" : net_.output_names()[0];
        return true;
    }

    // 4 个 TTA 变体（不含原图）：旋转 ±8°、亮度 ×0.90 / ×1.10。
    // 旋转补边用 BORDER_REPLICATE，避免引入训练里没有的黑色暗角。
    static void variants32(const cv::Mat& img32, std::vector<cv::Mat>& out)
    {
        out.clear();
        if (img32.empty()) return;
        const cv::Point2f c((img32.cols - 1) * 0.5f, (img32.rows - 1) * 0.5f);
        for (float ang : {-8.0f, 8.0f}) {
            const cv::Mat m = cv::getRotationMatrix2D(c, ang, 1.0);
            cv::Mat r;
            cv::warpAffine(img32, r, m, img32.size(), cv::INTER_LINEAR,
                           cv::BORDER_REPLICATE);
            out.push_back(r);
        }
        for (float f : {0.90f, 1.10f}) {
            cv::Mat b;
            img32.convertTo(b, CV_8U, f, 0.0);   // >1 时自动饱和到 255
            out.push_back(b);
        }
    }

    // 32×32 直接推理（TTA 用：变体已经是 32×32，不必再缩一次）
    // out8 非空时回填 8 类 softmax 概率，供"多帧 / 多变体平均"使用
    bool infer32(const cv::Mat& img32, int& digit, float& prob, float* out8 = nullptr) const
    {
        if (img32.empty() || img32.cols != kClsSize || img32.rows != kClsSize) return false;
        cv::Mat normed;
        const cv::Mat* src = &img32;
        if (preproc_lab_enabled().load()) {
            lab_clahe(img32, normed);
            src = &normed;
        } else if (hue_norm_enabled().load()) {
            hue_normalize(img32, normed);
            src = &normed;
        }
        cv::Mat rgb;
        cv::cvtColor(*src, rgb, cv::COLOR_BGR2RGB);

        // 填 ncnn Mat：chw，逐通道拷贝（RGB 顺序）
        ncnn::Mat in(kClsSize, kClsSize, 3);
        const float mean_vals[3] = {kMeanR * 255.f, kMeanG * 255.f, kMeanB * 255.f};
        const float norm_vals[3] = {1.f / (kStdR * 255.f), 1.f / (kStdG * 255.f),
                                    1.f / (kStdB * 255.f)};
        for (int c = 0; c < 3; ++c) {
            float* dst = in.channel(c);
            const unsigned char* s = rgb.ptr<unsigned char>(0) + c;
            for (int i = 0; i < kClsSize * kClsSize; ++i, s += 3) dst[i] = static_cast<float>(*s);
        }
        in.substract_mean_normalize(mean_vals, norm_vals);

        ncnn::Extractor ex = net_.create_extractor();
        if (ex.input(in_name_.c_str(), in) != 0) return false;
        ncnn::Mat out;
        if (ex.extract(out_name_.c_str(), out) != 0) return false;
        if (out.w < kClassCount) return false;
        if (out.elemsize != 4 || out.elempack != 1) return false;

        const float* logits = static_cast<const float*>(out.data);
        float l8[kClassCount];
        marginalize8(logits, out.w, l8);
        float p8[kClassCount];
        softmax8(l8, p8);
        int best = 0;
        for (int i = 1; i < kClassCount; ++i) {
            if (p8[i] > p8[best]) best = i;
        }
        digit = best + 1;
        prob = p8[best];
        if (out8 != nullptr) {
            for (int i = 0; i < kClassCount; ++i) out8[i] = p8[i];
        }
        return true;
    }

    // bgr64: 矫正后的贴纸图；返回数字 1~8 与 softmax 概率
    bool infer(const cv::Mat& bgr64, int& digit, float& prob) const
    {
        if (bgr64.empty()) return false;
        // 2026-12-01：**先缩到 32×32，再预处理** —— 和训练端一致
        // （训练时 CLAHE 跑在 32×32 的图上，这里如果先做 64 再缩，分布会偏）。
        cv::Mat small;
        cv::resize(bgr64, small, cv::Size(kClsSize, kClsSize), 0, 0, cv::INTER_AREA);
        return infer32(small, digit, prob, nullptr);
    }

private:
    ncnn::Net net_;
    std::string in_name_ = "in0";
    std::string out_name_ = "out0";
};

// ---------------------------------------------------------------- 3) 投票
// 按"图内位置槽位"累积：车在动，但同一张贴纸连续几帧的框位置变化有限，
// 用 x/y 容差匹配到同一个槽位；超时重置，避免旧结论污染下一次。
class DigitVoter {
public:
    struct Slot {
        int digit = 0;        // 当前领先数字 1~8，0=暂无
        float score = 0.f;    // 累积 softmax 概率
        int hits = 0;
        float cx = 0.f, cy = 0.f;
        std::int64_t last_ms = 0;
    };

    static constexpr float kAcceptProb = 0.60f;   // 单帧接受阈值（默认值）
    static constexpr float kSwitchProb = 0.75f;   // 改判阈值
    static constexpr std::int64_t kTimeoutMs = 800;
    static constexpr float kBoxTolX = 45.f;       // 槽位匹配容差（像素，320x240 坐标）
    static constexpr float kBoxTolY = 35.f;

    // 返回该位置当前的结论（可能还没 decided）
    const Slot* update(float cx, float cy, int digit, float prob, std::int64_t now_ms)
    {
        for (auto& s : slots_) {
            if (now_ms - s.last_ms > kTimeoutMs) continue;
            if (std::abs(s.cx - cx) <= kBoxTolX && std::abs(s.cy - cy) <= kBoxTolY) {
                apply(s, digit, prob, now_ms);
                s.cx = 0.7f * s.cx + 0.3f * cx;   // 位置平滑，跟着目标走
                s.cy = 0.7f * s.cy + 0.3f * cy;
                return &s;
            }
        }
        // 新槽位
        if (slots_.size() >= 8) {
            // 淘汰最旧的
            auto oldest = std::min_element(slots_.begin(), slots_.end(),
                                           [](const Slot& a, const Slot& b) {
                                               return a.last_ms < b.last_ms;
                                           });
            slots_.erase(oldest);
        }
        Slot s;
        s.cx = cx;
        s.cy = cy;
        s.last_ms = now_ms;
        apply(s, digit, prob, now_ms);
        slots_.push_back(s);
        return &slots_.back();
    }

    // 单帧通过 kAcceptProb 就会把 digit 写进槽位，因此 digit != 0 即"识别到了"。
    // 不要求多帧累积：现场要求看到就锁；误锁由决策层"更大数字立即改判"兜底。
    static bool decided(const Slot& s) { return s.digit != 0; }

private:
    static void apply(Slot& s, int digit, float prob, std::int64_t now_ms)
    {
        // 2026-12-02：阈值改成运行时可调（accept_prob_ref）。
        // 开 TTA 时分布会被压平，要同步把阈值从 0.60 降到约 0.45。
        if (prob < accept_prob_ref().load()) {   // 拿不准的帧直接丢
            s.last_ms = now_ms;
            return;
        }
        s.last_ms = now_ms;
        if (digit == s.digit) {
            s.score += prob;
            s.hits += 1;
        } else if (s.digit == 0 || prob >= kSwitchProb) {
            s.digit = digit;
            s.score = prob;
            s.hits = 1;
        }
        // 否则：新数字不够确定，维持原结论（防抖）
    }

    std::vector<Slot> slots_;
};

}  // namespace digit
