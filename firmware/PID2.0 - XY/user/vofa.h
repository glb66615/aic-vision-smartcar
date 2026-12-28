#ifndef _VOFA_H_
#define _VOFA_H_

#include "zf_common_headfile.h"
#include "zf_driver_uart.h"
#include "param.h"

/* ---- VOFA 模式 ---- */
#define VOFA_MODE_NONE     0
#define VOFA_MODE_SPEED    1   /* mo: 速度环 7 通道 */
#define VOFA_MODE_STEER    2   /* ms: 方向环 9 通道 */
#define VOFA_MODE_IMU      3   /* mi: 陀螺仪/姿态 9 通道 */

extern uint8 g_vofa_mode;
extern uint8 g_vofa_active;
extern uint8 g_vofa_enabled;   /* 0=未初始化(安全短路)，1=无线已开 */

/* UART RX 中断回调（在用户 UART ISR 中调用） */
void cm_uart2_rx_push(uint8 ch);   /* UART_1 无线串口 */
void cm_uart4_rx_push(uint8 ch);   /* UART_4 香橙派有线串口 H5 */

/* 初始化 */
void wireless_init(void);

/* 主循环调用（轮询 UART 命令，~10ms 一次） */
void wireless_task(void);

/* 遥测发送（主循环调用，~10ms 一次） */
void vofa_task(void);

/* JustFloat 协议发送 */
void vofa_send(float *ch, uint8 n);

/* 非阻塞字节发送（只等 TX FIFO 空位），供 link.c 应答复用 */
void wireless_send(const uint8 *p, uint32 len);

/* 向 H5 座（UART_4，香橙派）发送字节，供 link.c 下发握手/应答 */
void h5_send(const uint8 *p, uint32 len);

#endif
