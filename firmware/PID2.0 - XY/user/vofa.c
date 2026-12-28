#include "vofa.h"
#include "link.h"
#include "param.h"
#include "contro.h"
#include "imu_app.h"
#include "prof.h"
#include "zf_driver_uart.h"
#include "zf_common_headfile.h"
#include <string.h>

/* uart1_isr 已集中到 cm7_0_isr.c，接收字节经 cm_uart2_rx_push 送入本文件环形缓冲 */


/* ============================================================
 * JustFloat 协议尾巴
 * ============================================================ */
static const uint8 vofa_tail[4] = {0x00, 0x00, 0x80, 0x7f};

uint8 g_vofa_mode   = VOFA_MODE_NONE;
uint8 g_vofa_active = 0;
uint8 g_vofa_enabled = 0;     /* 初始化后置 1，主循环据此短路防 hardfault */

/* 10ms 周期下的发送分频：10 = 1Hz, 1 = 100Hz */
#define VOFA_SEND_DIV   1


/* ============================================================
 * UART RX 环形缓冲
 * ============================================================ */
#define RX_BUF_LEN 64
static volatile uint8 rx_buf[RX_BUF_LEN];
static volatile uint8 rx_head = 0;
static volatile uint8 rx_tail = 0;

void cm_uart2_rx_push(uint8 ch)
{
    uint8 next = (uint8)((rx_head + 1) % RX_BUF_LEN);
    if(next != rx_tail) { rx_buf[rx_head] = ch; rx_head = next; }
}

/* UART_4 独立缓冲（H5 香橙派链路），避免与 UART_1 ISR 竞争同一环形缓冲 */
static volatile uint8 rx4_buf[RX_BUF_LEN];
static volatile uint8 rx4_head = 0;
static volatile uint8 rx4_tail = 0;

void cm_uart4_rx_push(uint8 ch)
{
    uint8 next = (uint8)((rx4_head + 1) % RX_BUF_LEN);
    if(next != rx4_tail) { rx4_buf[rx4_head] = ch; rx4_head = next; }
}


/* ============================================================
 * 串口初始化
 * 只保留香橙派 H5 有线链路（UART_4）；无线 UART_1 已关闭
 * （VOFA 遥测和文本调参入口一并关闭，二进制协议只走 H5）
 * ============================================================ */
void wireless_init(void)
{
    uart_init(LINK_UART, LINK_UART_BAUD, LINK_UART_TX, LINK_UART_RX);
    uart_rx_interrupt(LINK_UART, 1);
    g_vofa_enabled = 1;
}


/* ============================================================
 * 命令解析
 * ============================================================ */
#define CMD_BUF_LEN 48
static char cmd_buf[CMD_BUF_LEN];
static uint8 cmd_idx = 0;

/* 简单浮点解析（避免链接 sscanf） */
static float parse_float(const char *s)
{
    float val = 0.0f, digit_w = 0.1f;
    uint8 neg = 0, in_frac = 0;
    while(*s == ' ' || *s == '\t') s++;
    if(*s == '-') { neg = 1; s++; }
    else if(*s == '+') s++;
    while(1) {
        if(*s >= '0' && *s <= '9') {
            if(!in_frac) val = val * 10.0f + (float)(*s - '0');
            else         { val += (float)(*s - '0') * digit_w; digit_w *= 0.1f; }
            s++;
        } else if(*s == '.' && !in_frac) { in_frac = 1; s++; }
        else break;
    }
    return neg ? -val : val;
}

static int get_val(const char *s, const char *key, float *val)
{
    const char *p = strstr(s, key);
    if(p) {
        const char *q = p + strlen(key);
        if(*q == '-' || *q == '+' || *q == '.' || (*q >= '0' && *q <= '9')) {
            *val = parse_float(q);
            return 1;
        }
    }
    return 0;
}


static void cmd_exec(char *s)
{
    float f;

    /* ---- VOFA 模式切换 ---- */
    if(strcmp(s, "mo") == 0) { g_vofa_mode = VOFA_MODE_SPEED; g_vofa_active = 1; return; }
    if(strcmp(s, "ms") == 0) { g_vofa_mode = VOFA_MODE_STEER; g_vofa_active = 1; return; }
    if(strcmp(s, "mi") == 0) { g_vofa_mode = VOFA_MODE_IMU;   g_vofa_active = 1; return; }
    if(strcmp(s, "mq") == 0) { g_vofa_active = 0; return; }

    /* ---- 停车只走 H5 二进制 0x02 帧，文本 x/s 留空作调参入口保留 */

    /* ---- 目标速度 v+数值 ----
     * 上电发车走按键，0x02 普通停车后保持400ms自动恢复；未发车时 v 命令被拒绝
     * H5 上位机停车走二进制 0x02 帧 */
    if(s[0] == 'v' && (s[1] == '-' || s[1] == '+' || s[1] == '.' || (s[1] >= '0' && s[1] <= '9')))
    {
        float v = parse_float(s + 1);
        if(!g_car_started) return;               /* 未发车一律拒绝 */
        control_set_target(control_get_state(), v);
        return;
    }

#if CONTROL_ENABLE == 0
    /* ---- 舵机直接打脉宽 g+us（仅 CONTROL_ENABLE=0 调参模式） ----
     * 例：g1500 回中位，g1200 / g1800 看两侧极限
     * 用于标定 SERVO_CENTER_US / SERVO_LEFT_US / SERVO_RIGHT_US
     * ---- */
    if(s[0] == 'g' && (s[1] == '-' || s[1] == '+' || s[1] == '.' || (s[1] >= '0' && s[1] <= '9')))
    {
        float us = parse_float(s + 1);
        if(us < (float)SERVO_RIGHT_US) us = (float)SERVO_RIGHT_US;
        if(us > (float)SERVO_LEFT_US)  us = (float)SERVO_LEFT_US;

        CarControl_t *sc = control_get_state();
        if(sc) sc->out.servo_pwm_us = (uint16)us;
        servo_pwm_set((uint16)us);
        return;
    }

    /* ---- 电机直接开环占空比 m+数值(-50~50)（仅 CONTROL_ENABLE=0 调参模式） ----
     * 例：m30 双轮 30% 正转，m-20 双轮 20% 反转，m0 停
     * 用于开环测电机方向、校准 ENCODER_MAX_SPEED */
    if(s[0] == 'm' && (s[1] == '-' || s[1] == '+' || s[1] == '.' || (s[1] >= '0' && s[1] <= '9')))
    {
        float duty = parse_float(s + 1);
        if(duty >  MOTOR_CMD_MAX) duty =  MOTOR_CMD_MAX;
        if(duty < -MOTOR_CMD_MAX) duty = -MOTOR_CMD_MAX;

        CarControl_t *mc = control_get_state();
        if(mc) {
            mc->out.motor_l_pwm = duty;
            mc->out.motor_r_pwm = duty;
        }
        motor_pwm_set(duty, duty);
        return;
    }

    /* ---- 航向转向（yaw steer，仅 CONTROL_ENABLE=0 调参模式） ---- */
    if(s[0] == 'y')
    {
        extern volatile float g_yaw_disp;
        CarControl_t *yc = control_get_state();
        if(!yc) return;
        if(strcmp(s, "yh") == 0) { control_yaw_steer(yc, g_yaw_disp); return; }
        if(strcmp(s, "yq") == 0) { control_yaw_steer_off(yc);         return; }
        if(s[1] == '-' || s[1] == '+' || s[1] == '.' || (s[1] >= '0' && s[1] <= '9'))
        {
            control_yaw_steer(yc, g_yaw_disp + parse_float(s + 1));
        }
        return;
    }
#endif

    /* ---- PID 在线调参 ----
     * sp/si  = 速度环共用 Kp/Ki（左右轮同时写入）
     * sfl/sfr = 左/右轮前馈增益 [0,1]，输出 = kf*目标 + PI(偏差)
     * kp/kd  = 方向环 Kp/Kd
     * ---- */
    CarControl_t *c = control_get_state();
    if(!c) return;

    if(get_val(s, "sp",  &f)) c->spd_pid_l.kp = c->spd_pid_r.kp = f;
    if(get_val(s, "si",  &f)) c->spd_pid_l.ki = c->spd_pid_r.ki = f;
    if(get_val(s, "sfl", &f)) c->spd_kf_l = f;
    if(get_val(s, "sfr", &f)) c->spd_kf_r = f;
    if(get_val(s, "kp",  &f)) c->dir_pid.kp  = f;
    if(get_val(s, "kd",  &f)) c->dir_pid.kd  = f;   /* 单环兜底时的 D */
    if(get_val(s, "kdr", &f)) c->yaw_rate_kd = f;   /* 串级内环 D（陀螺角速度） */
    if(get_val(s, "pkp", &f)) c->pos_pid.kp  = f;   /* 串级外环 P（偏差→目标角） */
    if(get_val(s, "pkd", &f)) c->pos_pid.kd  = f;   /* 串级外环 D（前瞻前馈） */
}


static void cmd_feed(char c)
{
    if(c == '\r' || c == '\n') {
        if(cmd_idx > 0) {
            cmd_buf[cmd_idx] = '\0';
            cmd_exec(cmd_buf);
            cmd_idx = 0;
        }
        return;
    }
    if(cmd_idx < CMD_BUF_LEN - 1) {
        if(c >= 'A' && c <= 'Z') c += 32;    /* 小写化 */
        cmd_buf[cmd_idx++] = c;
    } else cmd_idx = 0;
}


void wireless_task(void)
{
    if(!g_vofa_enabled) return;     /* 未初始化短路，防 hardfault */

    static uint8 idle = 0;
    if(rx4_tail == rx4_head) {
        if(cmd_idx > 0 && ++idle >= 7) {
            /* idle≥7 表示 7×30ms≈210ms 无新字符，自动执行缓冲命令 */
            cmd_buf[cmd_idx] = '\0';
            cmd_exec(cmd_buf);
            cmd_idx = 0;
            idle = 0;
        }
        return;
    }
    idle = 0;
    /* 无线 UART_1 已关闭，只处理 H5（UART_4）：先喂二进制帧状态机，非协议字节再交文本命令 */
    while(rx4_tail != rx4_head) {
        uint8 ch = rx4_buf[rx4_tail];
        rx4_tail = (uint8)((rx4_tail + 1) % RX_BUF_LEN);
        if(!link_feed_byte(ch)) cmd_feed((char)ch);
    }
}


/* ============================================================
 * JustFloat 发送
 * 逐字节只等 TX FIFO 空位（不等整帧发完），硬件后台排空：
 * 库函数 uart_write_buffer 每字节死等 IsTxComplete，一帧 40B
 * 在 115200 下阻塞约 3.5ms，且 PIT_CH0/CH1 同优先级无法抢占，
 * 会拖延 10ms 控制节拍；此处 ISR 内占用降到微秒级
 * ============================================================ */
static void vofa_push(const uint8 *p, uint32 len)
{
    volatile stc_SCB_t *scb = get_scb_module(WIRELESS_UART);
    while(len--)
    {
        while(Cy_SCB_UART_Put(scb, (uint32)*p++) == 0u) { }
    }
}

void vofa_send(float *ch, uint8 n)
{
    vofa_push((const uint8 *)ch, (uint32)n * sizeof(float));
    vofa_push(vofa_tail, 4u);
}

void wireless_send(const uint8 *p, uint32 len)
{
    vofa_push(p, len);
}


/* H5（UART_4）发送：只在有数据时占用 CPU，硬件后台排空 */
void h5_send(const uint8 *p, uint32 len)
{
    volatile stc_SCB_t *scb = get_scb_module(LINK_UART);
    while(len--)
    {
        while(Cy_SCB_UART_Put(scb, (uint32)*p++) == 0u) { }
    }
}


/* ============================================================
 * 遥测调度
 * ============================================================ */
void vofa_task(void)
{
    /* 无线 UART_1 已关闭，VOFA JustFloat 遥测停止；
     * 避免调用 get_scb_module(WIRELESS_UART) 访问未初始化模块 hardfault */
}
