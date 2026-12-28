#ifndef ISP_H
#define ISP_H

#include "zf_common_headfile.h"

/* IPS200 接口类型：SPI 版 / 8 位并口版，按实际屏改 */
#define ISP_IPS_TYPE            IPS200_TYPE_SPI


/* 控制节拍计数（10ms 加一），定义在 main_cm7_0.c 的 pit 中断里 */
extern volatile uint32 g_pit_tick;

/* 初始化屏幕 */
void isp_init(void);

/* 显示编码器累积值与方向，主循环轮询调用（内部 10ms 分片节流） */
void isp_task(void);

#endif /* ISP_H */
