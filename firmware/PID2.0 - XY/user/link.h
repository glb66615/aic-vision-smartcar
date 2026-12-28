#ifndef LINK_H
#define LINK_H

#include "zf_common_headfile.h"

/* ============================================================
 * 上位机（香橙派 H5, UART_4）双向二进制链路
 *
 * 帧格式: AA 55 | CMD | LEN | PAYLOAD... | CRC8 | 0D
 *   LEN     ≤ 16
 *   CRC8    poly 0x07，覆盖 CMD+LEN+PAYLOAD
 *   所有多字节字段小端
 *
 * 上位机 → 车（接收）
 *   0x01 握手      LEN=0   无负载，收到即回 0x81
 *   0x02 停车      LEN=0   反打100ms+零输出400ms后自动恢复发车，无回报
 *   0x03 终点      LEN=0   到位反打停死并锁存，真停稳后回 0x13；之后只能按键复位
 *   0x06 循迹偏差  LEN=4   float，±100，正=画面右侧；未发车静默丢弃
 *
 * 车 → 上位机（发送）
 *   0x81 握手应答  LEN=1   status 0=OK
 *   0x10 姿态      LEN=8   float yaw(度) + float yaw_rate(度/s)
 *   0x11 轮速里程  LEN=12  float 实际速度 + int32 左里程 + int32 右里程
 *   0x13 终点完成  LEN=1   status 0=已停死 / 1=重复收到 / 2=超时未停稳，发 3 份
 *
 * 收发统一 30ms 节拍（10ms 慢任务分频 3）
 * ============================================================ */

/* ---- 上位机 → 车 ---- */
#define LINK_CMD_HANDSHAKE  0x01    /* 握手，LEN=0 */
#define LINK_CMD_STOP       0x02    /* 停车（反打100ms+保持400ms后自动恢复发车），LEN=0 */
#define LINK_CMD_FINISH     0x03    /* 终点，LEN=0：停死并锁存，只能按键复位 */
#define LINK_CMD_OFFSET     0x06    /* 循迹偏差，LEN=4，float，±100，正=画面右侧 */

/* ---- 车 → 上位机（单向上报） ---- */
#define LINK_CMD_HANDSHAKE_ACK  0x81    /* 握手应答，LEN=1，status */
#define LINK_CMD_ATTITUDE       0x10    /* LEN=8  float yaw(度) + float yaw_rate(度/s) */
#define LINK_CMD_WHEEL          0x11    /* LEN=12 float speed(归一化) + int32 左里程 + int32 右里程 */
#define LINK_CMD_FINISH_DONE    0x13    /* 终点完成，LEN=1，status */

/* ---- 收发周期 ---- */
#define LINK_PERIOD_DIV         3               /* 30ms = 3 × 10ms 慢任务 */
#define LINK_HS_TIMEOUT_TICKS   100             /* 100 × 30ms = 3s 未见握手判超时 */
#define LINK_OFFSET_TIMEOUT_TICKS 40            /* 40 × 10ms = 400ms 偏差超时 */

/* 链路状态（屏幕显示用） */
#define LINK_HS_IDLE            0       /* 上电等待上位机握手 */
#define LINK_HS_READY           2       /* 通信正常 */
#define LINK_HS_FAIL            3       /* 超时未收到握手 */

/* ---- 字节入口 ----
 * 返回 1 = 被二进制帧消费；0 = 非协议字节（转交文本命令解析）
 * 在 wireless_task 的接收循环里逐字节调用 */
uint8 link_feed_byte(uint8 b);

/* ---- 30ms 任务：握手超时（cm7_0_isr.c） ---- */
void  link_task(void);

/* ---- 30ms 任务：上报姿态帧 / 轮速里程帧 ---- */
void  link_telemetry(void);

/* 链路握手状态 */
uint8 link_hs_state(void);

/* ---- 视觉偏差（控制中断每 10ms 取一次） ---- */
uint8 link_steering_active(void);       /* 1=偏差有效且已发车 */
float link_steering_error(void);        /* 无效时返回 0 */

#endif /* LINK_H */
