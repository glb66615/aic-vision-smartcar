// 纯 OpenCV 目标定位（替代 YOLO）：锥桶 / 红色禁区 / 数字贴纸
//
// 为什么不用 YOLO 了：
//   Zero 2W 上 ncnn 跑 320 输入要 ~200ms（2 个核吃满），占了整机近 80% 的算力，
//   结果就是 USB 摄像头被饿停流（select() timeout，实测 30 秒~2 分钟必挂一次）。
//   而这三个目标都是"颜色 + 形状"特征极强的东西，HSV 阈值 + 形态学 + 椭圆拟合
//   每帧只要 3~5ms，算力一下子降下来，顺带把相机停流的问题也解决了。
//
// 三类目标的判据（全部在**逆透视前**的 320x240 工作画幅上算）：
//   贴纸 cls0：蓝色椭圆（H≈95~150）→ 面积/实心度/长短轴过滤 → 内部要有白字
//              定位到框之后，主循环再把框投到俯视图做蓝圆矫正 + CNN 认 1~8
//   锥桶 cls1：橙红实心竖立块（H≈0~20，高亮、高饱和，高度 ≥ 宽度）
//   红区 cls2：纯红细框（H 跨 0 点：0~10 与 170~180），横向铺开且中间是空的
//
// 所有阈值都可从外部改（target::Detector::p），方便现场不重编译调参。
#pragma once

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include "vision/red_gate.hpp"  // 红区大小闸门（v2.7），纯算术可本地单测

namespace target {

// 类别编号：0=数字贴纸 1=锥桶 2=红色禁区（和上位机/日志的约定）
enum Kind { kSticker = 0, kCone = 1, kRedZone = 2 };

inline const char* kind_name(int cls)
{
    switch (cls) {
        case kSticker: return "sticker";
        case kCone: return "cone";
        case kRedZone: return "redzone";
        default: return "?";
    }
}

struct Det {
    int cls = kSticker;
    cv::Rect box;          // 逆透视前坐标（320x240 工作画幅）
    float score = 0.f;     // 0~1，只用于日志显示（面积/形状综合分，不是概率）
    cv::RotatedRect ell;   // 贴纸才有意义：拟合出来的椭圆
    bool has_ell = false;
};

// 阈值。面积类阈值都以 320x240 为基准，实际分辨率会自动按面积比缩放，
// 所以换成 640x480 采集也不用改一遍。
struct Params {
    // ---------------- 数字贴纸（蓝色椭圆）
    int h_lo = 95;             // 色相下限
    int h_hi = 150;            // 色相上限
    int s_min = 40;            // 饱和度下限（蓝色地垫也在此范围内，靠面积/形状区分）
    int v_min = 20;            // 亮度下限
    int v_max = 255;           // 亮度上限
    int area_min = 45;         // 面积下限（320x240 像素）
    // 2026-11-26 现场：贴纸斜视被压成 14x5、蓝像素只有 59~69px，原来 area_min=90 /
    // axis_min=7 直接挡掉 → "录制原图里一个数字框都没有"。90/7 → 45/4 后这个距离就能出框。
    // 代价：14x5 放大到 64x64 再喂 CNN，数字多半读不准，会显示 "?"；等贴纸靠近才认得出。
    // 这两条已接到上位机在线参数（sticker_area_min / sticker_axis_min），现场可随时调。
    int area_max = 6000;       // 面积上限：蓝色地垫是大块，超过就是地垫，不是贴纸
    // 2026-12-02 面积-远近自洽闸：远处的目标不可能有这么大的牌。
    // 现场症状（8083 截图）：环岛中心岛在 1.5~2.5m 处被当成贴纸，掩码面积 ≈3500px、
    // 行 122~155，面积 45~6000 / 填充率 0.785 / 长短轴 4.3 / 字形离散度 全部放行，
    // CNN 读出 "1!" 60% —— 差一步把车带向中心岛。
    // 判据依据（同帧实测）：真牌在 row173 只有 ~1000px，按 1/d² 外推到 row160 约 700px。
    // 取 far_area_max=1100 有 1.5 倍余量；近处的牌（bb.y>170）无论多大都不受影响。
    // 两条都接到上位机（sticker_far_row / sticker_far_area_max），far_area_max=0 即关闭。
    int far_row = 160;         // 外接框顶边高于该行 = "远处"目标
    int far_area_max = 1100;   // 远处目标的填充面积上限（像素，<=0 表示不限）
    float fill_min = 0.55f;    // 填充率下限：填充面积 / 外接框面积（实心椭圆约 0.78）
    float aspect_max = 6.0f;   // 长短轴比上限（斜看是很扁的椭圆，但不会扁过 6:1）
    float axis_min = 4.f;      // 短轴下限（再小就算认出来 CNN 也读不清；4 是"能看到框"的下限）
    // 2026-12-01：字体颜色会变（赛题条款），"必须有白字"改成"圆内要有字形"。
    //   glyph_contrast_min：椭圆内 max(std_V, 0.8*std_S) 的下限。
    //     实测（实拍帧原地改色）：有字 19~78，把字抹掉后 ≤0.2 → 取 12 有余量。
    //   plate_frac_min：椭圆内属于"牌色"的像素比例下限，
    //     防止"一圈蓝边 + 大片亮路面"被当成牌（原来靠 white_ratio_hi 挡这个）。
    bool require_glyph = true;
    float glyph_contrast_min = 12.0f;
    float plate_frac_min = 0.45f;

    // ---------------- 锥桶（橙红实心竖立块）
    int cone_h_lo = 0;
    // 上限 20 → 25：现场锥桶是"橙偏红"，实测有像素落在 H 22~24，
    // 卡 20 会把锥桶上半截漏掉，剩下的底座就被红区那一路捡走了。
    int cone_h_hi = 25;
    int cone_s_min = 110;
    int cone_v_min = 110;
    int cone_area_min = 120;
    int cone_area_max = 20000;
    // 高/宽 下限 0.9 → 0.75：锥桶被裁剪线切掉上半截、或离得远时高宽比会变小，
    // 卡 0.9 会让它掉出锥桶类、被当成红区。红区实测 0.54，0.75 仍然进不来。
    float cone_h_over_w = 0.75f;
    // 实心度下限：锥桶带阴影/反光时凸包会比轮廓大一圈，实测板端那个橙红锥桶是 0.79，
    // 卡 0.80 会把它整颗丢掉，所以放到 0.70。
    float cone_solidity_min = 0.70f;
    // 新增：填充率下限。锥桶是**实心立体**（实测 0.59~0.62），红区是空心细框（0.28~0.31），
    // 这一条把"红区被误当锥桶"也挡掉，和 red_fill_max 形成双向互斥。
    float cone_fill_min = 0.45f;

    // ---------------- 红色禁区（纯红细框）
    // 注意：红色细线和地面混在一起时饱和度会掉到 60 左右（板端实拍红框线条 S≈50~70），
    // 所以 s_min 不能照抄锥桶的 110，否则整条框都进不了掩码。
    int red_h_hi = 20;             // 前半段色相上限（红框线条实测 H≈10~18）
    int red_h_lo2 = 165;           // 后半段色相下限（红跨 0 点）
    int red_s_min = 55;
    int red_v_min = 40;
    int red_area_min = 120;
    // 红色像素数上限。原来是 40000，对"细框"等于没有上限（细框的红色像素只占外接框四成），
    // 结果立柱/墙面上的大片红也被当成红区。2026-11-25 现场定：默认 20000，可在上位机改。
    int red_area_max = 20000;
    // 外接框面积上限（0=不限）。这才是"框太大就别认"的那道闸：框大、红像素少
    // （比如跨了半个画面的红白条纹立柱）靠 red_area_max 是挡不住的。
    int red_box_area_max = 20000;
    // 红色像素 / 外接框 上限：细框中间是空的（实测板端红框 0.28~0.31），实心红块会到 0.8+
    // 0.58 → 0.45：原来 0.58 只比锥桶的 0.59 低 0.01，等于没有区分力；
    // 红区实测 0.28~0.31，留 0.45 仍有充足余量。
    float red_fill_max = 0.45f;
    // 新增：**亮红占比**上限。红区是画在地上、被地面冲淡的红色（S 中位 74）；
    // 立体的红色物体（锥桶/红牌）饱和度顶满（S 中位 250）。
    // 判据 = 红掩码里 "S>110 且 V>150" 的像素占红像素的比例。
    // 实测：锥桶 84%、红区 6% —— 这条把两类分得最开，是"锥桶被认成红区"的正面解。
    float red_max_bright_sat_frac = 0.50f;
    // 红区在地面上，必然落在画面下半部。这条挡掉背景里的橙色/红色杂物
    // （实测误检了一个 y=51 的橙色物体，加上这条就没了）。
    float red_min_bottom_ratio = 0.45f;

    // ================= 通用：只认裁剪线以下的目标 =================
    // raw_crop_top 以上是相机拍到的背景（墙、椅子、门框、红白条纹立柱），不属于赛道。
    // 以前检测跑在抹黑之前，整幅 320x240 都参与，于是背景里的东西被当成锥桶/红区，
    // 而人看的是裁剪后的画面 —— 框就"凭空"出现在赛道上（实测 [cone 245,86] 就是这种）。
    // 0 = 不限制（保持旧行为）；现场由 raw_crop_top 驱动，见 capture_cv.cpp 里 p.min_y 的赋值。
    int min_y = 0;
};

class Detector {
public:
    struct Result {
        std::vector<Det> items;
        int ms = 0;            // 本帧检测耗时
    };

    Params p;

    // 检测结果直接给主循环用（同步、无锁）。320x240 上单帧约 3~5ms。
    void detect(const cv::Mat& bgr, Result& out)
    {
        out.items.clear();
        if (bgr.empty() || bgr.cols < 32 || bgr.rows < 24) return;
        const auto t0 = std::chrono::steady_clock::now();

        const int W = bgr.cols, H = bgr.rows;
        const double sc = static_cast<double>(W) * H / (320.0 * 240.0);   // 面积缩放
        const double lin = std::sqrt(sc);                                  // 长度缩放

        cv::cvtColor(bgr, hsv_, cv::COLOR_BGR2HSV);

        det_stickers(bgr, hsv_, sc, lin, out.items);
        det_cones(hsv_, sc, out.items);
        det_red_zones(hsv_, sc, out.items);

        out.ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                      std::chrono::steady_clock::now() - t0)
                                      .count());
    }

private:
    // 裁剪线以上的背景目标直接丢：判据是"目标底边在裁剪线以下"。
    // 为什么不用"把掩码顶部清零"：那样会把"上半截在裁剪线以上"的真实目标切成半截，
    // 长宽比一变形就会被错分类（实测远处红锥桶被切成底座，锥桶→误判成红区）。
    // 按底边过滤能保住目标的真实形状，纯粹在背景里的东西（底边也在线上）依然会被丢掉。
    bool above_crop_line(const cv::Rect& bb) const
    {
        return p.min_y > 0 && bb.y + bb.height <= p.min_y;
    }

    // ---------------- 贴纸：蓝色椭圆 + 白字
    void det_stickers(const cv::Mat& bgr, const cv::Mat& hsv, double sc, double lin,
                      std::vector<Det>& out)
    {
        const int W = bgr.cols, H = bgr.rows;
        // 复用缓冲：首次按画面尺寸分配一次，之后每轮用完就把用过的区域清 0（保持全零）
        if (fill_.rows != H || fill_.cols != W) {
            fill_ = cv::Mat::zeros(H, W, CV_8U);
            ell_mask_ = cv::Mat::zeros(H, W, CV_8U);
        }
        cv::inRange(hsv, cv::Scalar(p.h_lo, p.s_min, p.v_min),
                    cv::Scalar(p.h_hi, 255, p.v_max), mask_);
        // 开运算去细碎噪点；**大核**闭运算把椭圆中间的白字填平。
        // 这个核必须够大：贴纸上的数字笔画经常有 10 像素宽，小核（3~5）填不平，
        // 结果是"蓝环"而不是"实心椭圆"，后续按外接框算的实心度会一路掉到 0.5 以下被误丢
        // （实测板端那个"4"贴纸就是这么被漏掉的）。
        cv::morphologyEx(mask_, mask_, cv::MORPH_OPEN, k_open_);
        cv::morphologyEx(mask_, mask_, cv::MORPH_CLOSE, k_sticker_);
        contours_.clear();
        cv::findContours(mask_, contours_, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        for (const auto& c : contours_) {
            const cv::Rect bb = cv::boundingRect(c);
            if (above_crop_line(bb)) continue;   // 底边还在裁剪线以上 = 背景，不是赛道上的目标
            // 贴边 = 椭圆被画面切掉了一部分，拟合出来的长短轴一定不准，直接跳过
            if (bb.width <= 0 || bb.height <= 0) continue;
            if (bb.x <= 1 || bb.y <= 1 || bb.x + bb.width >= W - 1 ||
                bb.y + bb.height >= H - 1) {
                continue;
            }
            if (c.size() < 5) continue;

            // 实心度改成"填充面积 / 外接框面积"：
            // contourArea 对"中间有白字洞"的贴纸算出来偏小（只是那圈蓝的面积），
            // 用 drawContours(FILLED) 把洞补上再统计，才是贴纸真正的体量。
            cv::drawContours(fill_, std::vector<std::vector<cv::Point>>{c}, 0,
                             cv::Scalar(255), cv::FILLED);
            const double filled = cv::countNonZero(fill_(bb));
            cv::rectangle(fill_, bb, cv::Scalar(0), cv::FILLED);   // 清掉，下一轮复用
            if (filled < p.area_min * sc || filled > p.area_max * sc) continue;
            // 2026-12-02：面积必须和远近自洽 —— 远处的目标不可能是这么大的牌。
            // 只拦"又远又大"：近处的大牌（row>170）完全不受影响。
            if (p.far_area_max > 0 && bb.y < p.far_row &&
                filled > p.far_area_max * sc) {
                continue;
            }
            const double fill_ratio = filled / (static_cast<double>(bb.width) * bb.height);
            if (fill_ratio < p.fill_min) continue;

            cv::RotatedRect ell;
            try {
                ell = cv::fitEllipse(c);
            } catch (const cv::Exception&) {
                continue;
            }
            const double major = std::max(ell.size.width, ell.size.height);
            const double minor = std::min(ell.size.width, ell.size.height);
            if (minor < p.axis_min * lin) continue;
            if (major / std::max(minor, 1e-6) > p.aspect_max) continue;

            // 内部字形：**按拟合出来的椭圆取**，不要用外接矩形。
            // 椭圆常常是斜的，外接矩形会把椭圆外的亮路面框进来。
            //
            // 2026-12-01 改判据：原来要求"圆里 V≥150 且 S≤80 的白像素占 2%~55%"，
            // 本质是**要求字是白的**；而赛题条款写明字体颜色会变（黄底黑字、彩底彩字）。
            // 实测（实拍帧原地改色，只改颜色一个变量）：
            //   现有判据 → 彩色底白字 0%、黄底黑字 0%、彩底彩字 0%
            //   新判据   → 全部可检出，且蓝底/紫底白字仍 100%
            // 新判据只看"圆内有没有东西"：像素亮度/饱和度的离散程度。
            //   有字时 max(std_V, 0.8·std_S) 实测 19~78；把字抹掉后 ≤0.2。
            // 另加 plate_frac_min 防止"一圈蓝边 + 大片亮路面"被当成牌（原上限 wr>0.55 的用意）。
            if (p.require_glyph) {
                // 2026-12-02 性能修复：**只在外接框 ROI 里算**，不要整帧扫。
                // 原来每一步（ellipse 填充 / countNonZero / meanStdDev / bitwise_and）
                // 都作用在 320x240 全帧上，每个轮廓约 1.16ms；画面里 6 个轮廓就是 7ms，
                // 板端实测占 HSV 检测 12.73ms 的 55%，也是主循环 core1 被顶到 86% 的原因。
                // 牌的 ROI 只有 30~40 像素宽，面积小 100 倍以上。
                // 2026-12-02 崩溃修复（现场实测每 15~25 分钟 abort 一次，exit code -6）：
                // RotatedRect::boundingRect() 是**拟合椭圆**的外接框，不保证落在画面内 ——
                // fitEllipse 对细长/残缺轮廓（崩溃前一帧实测是 [sticker 183,134 21x7] 这条
                // 21x7 的扁条）会拟合出比轮廓本身更大的椭圆。而下面 cv::Mat(hsv, rb) /
                // cv::Mat(mask_, rb) 的 ROI 构造**带断言**，越界立刻抛 cv::Exception；
                // 外层没有 try/catch → std::terminate → abort，而 8080~8083 四个端口
                // 全在这一个进程里，现场看到的就是"上位机离线 + 舵机不受控"。
                // 把 rb 夹进画面即可：椭圆本来就在画面内时，结果一个像素都不变。
                const cv::Rect rb = ell.boundingRect() & cv::Rect(0, 0, W, H);
                if (rb.width <= 0 || rb.height <= 0) continue;

                cv::Mat roi_mask = cv::Mat::zeros(rb.size(), CV_8U);
                cv::RotatedRect ell_roi = ell;
                ell_roi.center.x -= static_cast<float>(rb.x);
                ell_roi.center.y -= static_cast<float>(rb.y);
                cv::ellipse(roi_mask, ell_roi, cv::Scalar(255), cv::FILLED);
                const int roi_px = cv::countNonZero(roi_mask);
                if (roi_px <= 0) continue;

                cv::Scalar mean, sd;
                cv::meanStdDev(cv::Mat(hsv, rb), mean, sd, roi_mask);   // 逐通道 std：H,S,V
                cv::Mat roi_and;
                cv::bitwise_and(cv::Mat(mask_, rb), roi_mask, roi_and);
                const int plate_px = cv::countNonZero(roi_and);

                const double contrast = std::max(sd[2], sd[1] * 0.8);   // max(std_V, 0.8·std_S)
                if (contrast < p.glyph_contrast_min) continue;
                // 用 roi_px（真实椭圆像素数）而不是理论面积，plate_frac 才和原来口径一致
                const double plate_frac =
                    static_cast<double>(plate_px) / static_cast<double>(roi_px);
                if (plate_frac < p.plate_frac_min) continue;
            }

            Det d;
            d.cls = kSticker;
            d.box = bb;
            d.ell = ell;
            d.has_ell = true;
            d.score = static_cast<float>(std::min(1.0, fill_ratio));
            out.push_back(d);
        }
    }

    // ---------------- 锥桶：橙红实心竖立块
    void det_cones(const cv::Mat& hsv, double sc, std::vector<Det>& out)
    {
        cv::inRange(hsv, cv::Scalar(p.cone_h_lo, p.cone_s_min, p.cone_v_min),
                    cv::Scalar(p.cone_h_hi, 255, 255), mask_);
        // 纵向闭运算：锥桶上的白色反光条会把橙色切成两段，竖着接起来
        cv::morphologyEx(mask_, mask_, cv::MORPH_CLOSE, k_cone_);
        cv::morphologyEx(mask_, mask_, cv::MORPH_OPEN, k_open_);
        contours_.clear();
        cv::findContours(mask_, contours_, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        for (const auto& c : contours_) {
            const double a = cv::contourArea(c);
            if (a < p.cone_area_min * sc || a > p.cone_area_max * sc) continue;
            const cv::Rect bb = cv::boundingRect(c);
            if (above_crop_line(bb)) continue;   // 底边还在裁剪线以上 = 背景，不是赛道上的目标
            if (bb.height < bb.width * p.cone_h_over_w) continue;
            // 填充率：锥桶是实心立体（实测 0.59~0.62），红区细框只有 0.28~0.31。
            // 这一条是"红区被误当锥桶"的正面拦截。
            const double cone_fill =
                static_cast<double>(cv::countNonZero(mask_(bb))) /
                std::max(1.0, static_cast<double>(bb.width) * bb.height);
            if (cone_fill < p.cone_fill_min) continue;
            std::vector<cv::Point> hull;
            cv::convexHull(c, hull);
            const double hull_area = cv::contourArea(hull);
            if (hull_area <= 0.0) continue;
            const double solidity = a / hull_area;
            if (solidity < p.cone_solidity_min) continue;
            Det d;
            d.cls = kCone;
            d.box = bb;
            d.score = static_cast<float>(solidity);
            out.push_back(d);
        }
    }

    // ---------------- 红色禁区：纯红细框（中间空）
    void det_red_zones(const cv::Mat& hsv, double sc, std::vector<Det>& out)
    {
        // 红色在 HSV 上跨 0 点，必须两段一起取
        cv::inRange(hsv, cv::Scalar(0, p.red_s_min, p.red_v_min),
                    cv::Scalar(p.red_h_hi, 255, 255), mask_);
        cv::inRange(hsv, cv::Scalar(p.red_h_lo2, p.red_s_min, p.red_v_min),
                    cv::Scalar(180, 255, 255), mask2_);
        cv::bitwise_or(mask_, mask2_, mask_);
        cv::morphologyEx(mask_, mask_, cv::MORPH_CLOSE, k_fill_);
        contours_.clear();
        cv::findContours(mask_, contours_, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        for (const auto& c : contours_) {
            const cv::Rect bb = cv::boundingRect(c);
            if (above_crop_line(bb)) continue;   // 底边还在裁剪线以上 = 背景，不是赛道上的目标
            // 面积门槛用"红色像素数"而不是 contourArea：细框的外轮廓面积≈整个外接框，
            // 用 contourArea 会把一个 60x36 的细框算成 2000 多，跟实际体量差太远。
            const int red_px = cv::countNonZero(mask_(bb));
            if (red_px < p.red_area_min * sc) continue;
            // 大小闸门（v2.7）：红色像素数 + 外接框面积，任一超限直接丢弃。
            // 实测立柱/墙面那种横跨半屏的红白条纹框面积极大但红像素不多，
            // 只卡红像素数（旧版 40000）根本拦不住，必须再加一道框面积。
            if (!red_size_ok(red_px, bb.area(), sc, p.red_area_max, p.red_box_area_max)) {
                continue;
            }
            if (bb.width < bb.height) continue;       // 地面上的禁区是横向铺开的
            // ★ 亮红排除（2026-11-26）：红区是画在地上、被地面冲淡的红（S 中位 74），
            // 立体的红色物体（锥桶/红牌）饱和度顶满（S 中位 250）。
            // 判据 = 红掩码里 "S>110 且 V>150" 的像素占红像素的比例：
            //   实测锥桶 84%、红区 6%，阈值取 0.50 有 10 倍余量。
            // 这一条和 cone_fill_min 一起构成双向互斥，不再依赖"谁先跑"的次序。
            if (p.red_max_bright_sat_frac > 0.f) {
                cv::inRange(hsv, cv::Scalar(0, 111, 150), cv::Scalar(180, 255, 255), mask2_);
                cv::bitwise_and(mask2_, mask_, mask2_);
                const int bright_px = cv::countNonZero(mask2_(bb));
                if (red_px > 0 &&
                    static_cast<double>(bright_px) / red_px > p.red_max_bright_sat_frac) {
                    continue;
                }
            }
            // 红区是**画在地面上**的，不会被相机裁剪线切掉顶边；
            // 顶边压在裁剪线上说明这是个"立起来的东西"（远处的红锥桶/红牌），不是地面红区。
            // 实测：远处红锥桶的上半截在裁剪线以上，只剩底座时就会被误认成红区。
            if (p.min_y > 0 && bb.y <= p.min_y) continue;
            // 地面上画的禁区一定在画面下半部；上半部多是背景杂物（椅子、纸箱、门框）
            if (bb.y + bb.height < hsv.rows * p.red_min_bottom_ratio) continue;
            // 和已检出的锥桶重叠就别再报一次：锥桶也是红的，会被红色掩码扫到，
            // 靠"填充率"区分不稳（锥桶 0.52 ~ 细框 0.41 差得不多），直接按位置去重更可靠。
            bool on_cone = false;
            for (const Det& d : out) {
                if (d.cls != kCone) continue;
                const cv::Rect inter = bb & d.box;
                if (inter.area() > 0 &&
                    inter.area() > 0.3 * std::min(bb.area(), d.box.area())) {
                    on_cone = true;
                    break;
                }
            }
            if (on_cone) continue;
            // 细框判据：**红色像素**只占外接框的一小部分（实测板端红框 0.41，实心红块 0.8+）
            const double fill =
                static_cast<double>(red_px) /
                std::max(1.0, static_cast<double>(bb.width) * bb.height);
            if (fill > p.red_fill_max) continue;
            Det d;
            d.cls = kRedZone;
            d.box = bb;
            d.score = static_cast<float>(fill);
            out.push_back(d);
        }
    }

    cv::Mat hsv_;
    cv::Mat mask_;
    cv::Mat mask2_;
    cv::Mat fill_;       // 画"填充后的轮廓"，用来算真实体量
    cv::Mat ell_mask_;   // 拟合椭圆的实心掩码，用来精确统计椭圆内的白像素
    cv::Mat and_;
    std::vector<std::vector<cv::Point>> contours_;
    const cv::Mat k_open_ = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
    // 贴纸用大核：把贴纸中间的白字填平（见 det_stickers 里的注释）
    const cv::Mat k_sticker_ = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(13, 13));
    const cv::Mat k_fill_ = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    const cv::Mat k_cone_ = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 9));
};

}  // namespace target
