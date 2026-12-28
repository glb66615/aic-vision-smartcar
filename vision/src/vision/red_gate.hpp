// 红区候选框的大小闸门（v2.7 2026-11-25）
//
// 单独拎出来成一个不依赖 OpenCV 的小头文件，原因有两个：
//   1. vision/hsv_targets.hpp 里那份检测代码带 OpenCV，本机（开发机）没有 OpenCV 头，
//      整份编不了，闸门逻辑就永远没法在本地验证；
//   2. 这个闸门是纯算术（像素数 / 面积比阈值），和 HSV、轮廓一点关系都没有。
//
// 现场诉求（原话）：「红区有没有大小限制，没有就加一个，20000 以下才是，
// 大于这个数，就直接舍弃」。原来的上限是硬编码 40000 按"红色像素数"算，对细框形同虚设
// （细框的红色像素只占外接框四成，一个跨半屏的立柱也就几千个红像素），
// 结果墙上的红白条纹立柱被认成红区、画出一个占半屏的大框。
//
// 所以这里加两道闸：
//   - 红色像素数（red_px）    <= area_max      —— 控制"红的量"
//   - 外接框面积（w*h）       <= box_area_max  —— 控制"框的尺寸"（<=0 表示不限）
// 两个阈值都以 320x240 为基准，实际分辨率按面积比 sc 自动缩放（和本文件外其它阈值一致）。
#pragma once

namespace target {

// 返回 true = 这个候选框可以留；false = 直接丢弃。
// red_px       该框内红色像素数
// box_area     外接框面积 w*h（像素）
// sc           分辨率缩放系数 = W*H/(320*240)
// area_max     红色像素数上限（<=0 表示不限）
// box_area_max 外接框面积上限（<=0 表示不限）
inline bool red_size_ok(int red_px, int box_area, double sc,
                        int area_max, int box_area_max)
{
    if (sc <= 0.0) sc = 1.0;
    if (area_max > 0 && static_cast<double>(red_px) > area_max * sc) return false;
    if (box_area_max > 0 && static_cast<double>(box_area) > box_area_max * sc) return false;
    return true;
}

}  // namespace target
