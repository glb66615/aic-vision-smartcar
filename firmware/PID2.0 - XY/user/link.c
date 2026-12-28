#include "link.h"
#include "vofa.h"
#include "contro.h"

/* ---- 帧常量 ---- */
#define LINK_HEAD0      0xAA
#define LINK_HEAD1      0x55
#define LINK_TAIL       0x0D
#define LINK_MAX_LEN    16

/* ---- 应答状态 ---- */
#define LINK_ST_OK      0
#define LINK_ST_BADCMD  1
#define LINK_ST_REPEAT  1       /* 0x13 专用：重复收到终点指令，车已在终点 */
#define LINK_ST_TIMEOUT 2       /* 0x13 专用：超时仍未停稳 */


/* CRC8, poly 0x07, init 0x00 */
static uint8 link_crc8(const uint8 *p, uint8 len)
{
    uint8 crc = 0, i;
    while(len--) {
        crc ^= *p++;
        for(i = 0; i < 8; i++)
            crc = (crc & 0x80) ? (uint8)((crc << 1) ^ 0x07) : (uint8)(crc << 1);
    }
    return crc;
}

/* 组帧：AA 55 CMD LEN PAY... CRC8 0D */
static uint8 link_frame_build(uint8 *f, uint8 cmd, const uint8 *pay, uint8 len)
{
    uint8 i;
    f[0] = LINK_HEAD0; f[1] = LINK_HEAD1;
    f[2] = cmd; f[3] = len;
    for(i = 0; i < len; i++) f[4 + i] = pay[i];
    f[4 + len] = link_crc8(f + 2, (uint8)(len + 2));
    f[5 + len] = LINK_TAIL;
    return (uint8)(len + 6);
}

/* 小端写入 */
static void link_put_u32(uint8 *p, uint32 v)
{
    p[0] = (uint8)v; p[1] = (uint8)(v >> 8);
    p[2] = (uint8)(v >> 16); p[3] = (uint8)(v >> 24);
}

static void link_put_f32(uint8 *p, float v)
{
    union { float f; uint32 u; } c;
    c.f = v;
    link_put_u32(p, c.u);
}

static float link_get_f32(const uint8 *p)
{
    union { float f; uint32 u; } c;
    c.u = (uint32)p[0] | ((uint32)p[1] << 8) | ((uint32)p[2] << 16) | ((uint32)p[3] << 24);
    return c.f;
}

static void link_send_status(uint8 cmd, uint8 status, uint8 times)
{
    uint8 f[8];
    uint8 len, i;
    len = link_frame_build(f, cmd, &status, 1);
    for(i = 0; i < times; i++) h5_send(f, len);
}

static void link_reply(uint8 cmd, uint8 status)
{
    /* 应答连发 5 次，抵消串口偶发丢包；上位机按状态码去重即可
     * 只发 H5（UART_4），无线通道已关闭 */
    link_send_status((uint8)(cmd | 0x80), status, 5);
}



/* ============================================================
 * 视觉偏差状态（上位机 0x06 写入，控制中断 10ms 读取）
 * ============================================================ */
static volatile float  s_off_val   = 0.0f;
static volatile uint32 s_off_tick  = 0;
static volatile uint8  s_off_valid = 0;

extern volatile uint32 g_pit_tick;      /* main_cm7_0.c，10ms 递增 */

uint8 link_steering_active(void)
{
    return (uint8)(g_car_started && s_off_valid &&
                   (uint32)(g_pit_tick - s_off_tick) < LINK_OFFSET_TIMEOUT_TICKS);
}

float link_steering_error(void)
{
    return link_steering_active() ? s_off_val : 0.0f;
}


/* ============================================================
 * 链路握手：上位机主动，下位机只应答
 * ============================================================ */
static volatile uint8 s_hs_state = LINK_HS_IDLE;
static uint16 s_hs_tick = 0;

uint8 link_hs_state(void) { return s_hs_state; }


void link_task(void)
{
    /* 下位机不发任何握手帧，只做"迟迟收不到上位机握手"的超时提示 */
    if(s_hs_state != LINK_HS_IDLE) return;

    if(++s_hs_tick >= LINK_HS_TIMEOUT_TICKS)
    {
        s_hs_tick = 0;
        s_hs_state = LINK_HS_FAIL;
    }
}


/* ============================================================
 * 上报：只发 H5（香橙派），不与无线 VOFA 遥测混流
 *   0x10 姿态：偏航角(度) + 角速度(度/s)
 *   0x11 轮速：实际速度(归一化) + 左轮里程 + 右轮里程
 *   （0x02 普通停车不再回报 0x12；终点仍回报 0x13）
 * ============================================================ */
static uint8 s_finish_pending = 0;      /* 0x13 终点完成帧待发 */
static uint16 s_finish_tick = 0;        /* 0x13 等待计时（30ms 拍） */

#define LINK_FINISH_EPS     1.5f        /* |v| ≤ 此值才算真停稳，口径同 speed */
#define LINK_FINISH_TIMEOUT 40          /* 40 × 30ms = 1.2s，超时仍未停稳报 status=2 */

void link_telemetry(void)
{
    CarControl_t *c = control_get_state();
    uint8 f[20];
    uint8 pay[12];
    uint8 len;

    if(!c) return;

    link_put_f32(pay + 0, c->yaw_now);
    link_put_f32(pay + 4, c->yaw_rate);
    len = link_frame_build(f, LINK_CMD_ATTITUDE, pay, 8);
    h5_send(f, len);

    link_put_f32(pay + 0, (c->enc.speed_l + c->enc.speed_r) * 0.5f);
    link_put_u32(pay + 4, (uint32)c->enc.total_l);
    link_put_u32(pay + 8, (uint32)c->enc.total_r);
    len = link_frame_build(f, LINK_CMD_WHEEL, pay, 12);
    h5_send(f, len);

    /* 终点完成：反打结束"且"轮速真的归零才算停死；
     * 反打拍数是倒计时，不代表车停了（低速进线可能压根没反打），所以必须看速度 */
    if(s_finish_pending)
    {
        float v = (c->enc.speed_l + c->enc.speed_r) * 0.5f;

        s_finish_tick++;

        if(c->stop_state == STOP_SEQ_IDLE && fabsf(v) <= LINK_FINISH_EPS)
        {
            s_finish_pending = 0;
            link_send_status(LINK_CMD_FINISH_DONE, LINK_ST_OK, 3);
        }
        else if(s_finish_tick >= LINK_FINISH_TIMEOUT)
        {
            s_finish_pending = 0;
            link_send_status(LINK_CMD_FINISH_DONE, LINK_ST_TIMEOUT, 3);
        }
    }
}


/* ============================================================
 * 命令分发：握手 / 停车 / 终点 / 偏差
 * 发车：按键为最高优先级入口；0x02 保持结束会自动恢复发车，
 * 但 0x02 只在已发车（按键解锁过）时才生效，本模块不会冷启动
 * ============================================================ */
static void link_exec(uint8 cmd, const uint8 *pay, uint8 len)
{
    CarControl_t *c;

    /* 上位机应答帧（CMD|0x80）：只更新链路状态，不再回应答，避免应答的应答 */
    if(cmd & 0x80)
    {
        if((uint8)(cmd & 0x7F) == LINK_CMD_HANDSHAKE && len >= 1 && pay[0] == LINK_ST_OK)
        {
            s_hs_state = LINK_HS_READY;         /* 握手完成，屏幕显示 OK */
        }
        return;
    }

    if(cmd == LINK_CMD_HANDSHAKE)
    {
        s_hs_state = LINK_HS_READY;             /* 香橙派主动握手，同样建链 */
        link_reply(cmd, LINK_ST_OK);
        return;
    }

    if(cmd == LINK_CMD_STOP)
    {
        /* 普通停车是一个"完整动作"：反打100ms → 零输出400ms → 自动恢复发车。
         * 整动作只跑一遍：stop_state 非 IDLE 表示动作进行中，此时收到重发/重传的
         * 0x02 一律丢弃，不能把动作打断重来。动作结束（恢复发车）后立即回 IDLE，
         * 下一帧 0x02 正常生效——重发由上位机负责只发一次。
         * 未发车/终点锁存时忽略。按键优先级最高：按下即 control_start 中止整动作。
         * 不回报 0x12 */
        c = control_get_state();
        if(!c) return;
        if(c->finished || !g_car_started) return;
        if(c->stop_state != STOP_SEQ_IDLE) return;

        control_stop(c);
        g_car_started = 0;
        s_off_valid   = 0;
        return;
    }

    if(cmd == LINK_CMD_FINISH)
    {
        /* 终点：停死后锁存（finished=1），control_update 的门控会一直把电机压在 0，
         * 只有按键复位能解锁。未按键解锁时忽略，避免上电误触发锁存。
         * 重复收到（已锁存）只回 0x13 重复状态，不重新刹车。 */
        if(len != 0) { link_reply(cmd, LINK_ST_BADCMD); return; }

        c = control_get_state();
        if(!c) return;

        if(!g_car_started) return;          /* 未按键解锁：终点指令忽略 */

        if(c->finished)
        {
            /* 刹车期间重复收到也不重置计数；完成后才回重复状态 */
            if(c->stop_state != STOP_SEQ_BRAKE) link_send_status(LINK_CMD_FINISH_DONE, LINK_ST_REPEAT, 3);
            return;
        }

        /* 停车整动作期间丢弃：此时车还停在动作里（反打/保持），
         * 漏进一帧 0x03 会把车直接锁死在跑道上 */
        if(c->stop_state != STOP_SEQ_IDLE) return;

        control_finish(c);          /* 清速、取消保持计时、锁存 finished */
        g_car_started    = 0;
        s_off_valid      = 0;
        s_finish_pending = 1;       /* 停稳后回 0x13 */
        s_finish_tick    = 0;
        return;
    }

    if(cmd == LINK_CMD_OFFSET)
    {
        /* 循迹偏差：未发车静默丢弃，避免停车状态下堆积分；不回应答 */
        if(len != 4 || !g_car_started) { s_off_valid = 0; return; }
        s_off_val  = link_get_f32(pay);
        s_off_tick = g_pit_tick;
        s_off_valid = 1;
        return;
    }

    link_reply(cmd, LINK_ST_BADCMD);            /* 其余命令字不支持 */
}


/* ============================================================
 * 字节流状态机：AA 55 CMD LEN PAY... CRC 0D
 * CRC 或帧尾错误 → 丢帧回空闲，等下一个 0xAA 重同步
 * ============================================================ */
uint8 link_feed_byte(uint8 b)
{
    static uint8 state = 0, len = 0, idx = 0;
    static uint8 buf[LINK_MAX_LEN + 2];     /* cmd+len+payload，供 CRC */

    switch(state)
    {
        case 0:                             /* 等帧头 0xAA */
            if(b == LINK_HEAD0) { state = 1; return 1; }
            return 0;                       /* 非协议字节，交文本命令 */

        case 1:                             /* 等帧头 0x55 */
            state = (b == LINK_HEAD1) ? 2 : 0;
            return 1;

        case 2:                             /* CMD */
            buf[0] = b; state = 3; return 1;

        case 3:                             /* LEN */
            if(b > LINK_MAX_LEN) { state = 0; return 1; }
            buf[1] = b; len = b; idx = 0;
            state = (len > 0) ? 4 : 5; return 1;

        case 4:                             /* PAYLOAD */
            buf[2 + idx++] = b;
            if(idx >= len) state = 5;
            return 1;

        case 5:                             /* CRC 校验 */
            state = (b == link_crc8(buf, (uint8)(len + 2))) ? 6 : 0;
            return 1;

        case 6:                             /* 帧尾 */
            if(b == LINK_TAIL) link_exec(buf[0], buf + 2, len);
            state = 0; return 1;
    }
    state = 0;
    return 1;
}
