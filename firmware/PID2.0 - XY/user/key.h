/* ==========================================================================
 * key.h — 四按键档位切换接口（速度 / 冲刺距离 / 冲刺速度 / 前进3米）
 * --------------------------------------------------------------------------
 * 【注意事项】
 *   1. 档位枚举个数必须与 key.c 中 g_spd_val 等数组长度一致；注意头文件
 *      注释写的 4 档速度与 key.c 实际 3 档表（0.5/0.8/1.0）以 key.c 为准。
 *   2. app_key_scan 需在主循环以约 10ms 周期调用（消抖计数依赖该周期）。
 *   3. g_key4_pressed 由扫描置位、主循环消费后必须手动清零。
 * 【关键参数】
 *   按键1 速度档：0.5 / 0.8 / 1.0 m/s
 *   按键2 冲刺距离档：0.10 / 0.20 / 0.30 m
 *   按键3 冲刺速度档：0.8 / 1.0 m/s
 *   按键4：前进3米（兼系统启动门）
 * ========================================================================== */
#ifndef _APP_KEY_H_
#define _APP_KEY_H_

#include "zf_common_typedef.h"

/* 按键1：固定速度（0.4 / 0.6 / 0.8 / 1.0 m/s） */
typedef enum { SPD_04 = 0, SPD_06, SPD_08, SPD_10, SPD_COUNT } spd_gear_t;

/* 按键2：冲刺距离（10 / 20 / 30 cm） */
typedef enum { DIST_10 = 0, DIST_20, DIST_30, DIST_COUNT } dist_gear_t;

/* 按键3：冲刺速度（0.8 / 1.0 m/s） */
typedef enum { DASH_08 = 0, DASH_10, DASHV_COUNT } dash_gear_t;

extern const float g_spd_val[SPD_COUNT];
extern const float g_dist_val[DIST_COUNT];
extern const float g_dash_val[DASHV_COUNT];

extern spd_gear_t  g_spd_gear;
extern dist_gear_t g_dist_gear;
extern dash_gear_t g_dash_gear;

/* 按键4：前进3米触发标志（app_key_scan 设置，main 循环读取） */
extern bool g_key4_pressed;

void app_key_init(void);
void app_key_scan(void);

#endif
