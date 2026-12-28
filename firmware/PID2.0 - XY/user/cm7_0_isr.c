/*********************************************************************************************************************
* CYT4BB Opensourec Library 即（ CYT4BB 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 CYT4BB 开源库的一部分
*
* CYT4BB 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 文件名称          cm7_0_isr
* 适用平台          CYT4BB
*
* 修改记录
* 日期              作者                备注
* 2024-1-9      pudding            first version
* 2026-10-25                     适配 C 车模工程：PIT_CH0 10ms 控制回路，PIT_CH1 10ms 慢速任务（串口/屏幕）
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "zf_driver_uart.h"
#include "pid.h"
#include "contro.h"
#include "param.h"
#include "imu_app.h"
#include "vofa.h"
#include "link.h"
#include "isp.h"
#include "prof.h"

/* ---- main_cm7_0.c 中定义的全局对象 ---- */
extern CarControl_t    g_ctrl;
extern imu_sample_t    g_imu_sample;
extern volatile uint32 g_pit_tick;
extern volatile float  g_yaw_disp;

// **************************** PIT中断函数 ****************************
void pit0_ch0_isr(void)                 // 定时器通道 0 周期中断服务函数（10ms 控制节拍）
{
    PROF_BEGIN(a);                      /* DWT 探针：整拍计时起点（声明须在块首） */
    pit_isr_flag_clear(PIT_CH0);

    g_pit_tick++;

    /* 0. 控制初始化：放在 PIT 首个节拍内执行（上电后 10ms 生效），
     *    舵机中位 / PID 清零的时序由定时器统一调度 */
    static uint8 ctrl_inited = 0;
    if(!ctrl_inited)
    {
        control_init(&g_ctrl, TARGET_SPEED);
        ctrl_inited = 1;
    }

    /* 1. 编码器采集：与总控制开关无关，上电即可读数据 */
    encoder_read(&g_ctrl.enc);

    /* 2. 读 IMU + 偏航角上电置零（首个有效样本作为零位） */
#if 1   /* IMU 使能开关 */
    {
        PROF_BEGIN(b);
        imu_app_sample(&g_imu_sample);
        PROF_END(b, imu);
    }
    if(g_imu_sample.ready)
    {
        static uint8 yaw_zeroed = 0;
        static float yaw_zero   = 0.0f;
        float d;
        if(!yaw_zeroed) { yaw_zero = g_imu_sample.euler.yaw; yaw_zeroed = 1; }

        d = g_imu_sample.euler.yaw - yaw_zero;
        while(d >  180.0f) d -= 360.0f;
        while(d < -180.0f) d += 360.0f;
        g_yaw_disp = d;

        /* 姿态下发：航向误差由 control_update 按目标角计算（串级：外环→内环） */
        control_set_attitude(&g_ctrl, d, g_imu_sample.gyro_z, 1);
    }
    else
    {
        control_set_attitude(&g_ctrl, 0.0f, 0.0f, 0);   /* IMU 未就绪 → 单环兜底 */
    }
#endif

    /* 3. 方向源：上位机 0x06 偏差有效（400ms 内且已发车）则视觉接管，否则回退航向保持 */
    control_set_track_active(&g_ctrl, link_steering_active());
    control_set_track_error(&g_ctrl, link_steering_error());

    /* 4. 核心控制循环：姿态已在第 2 步下发，航向误差由 control_update 计算 */
    control_update(&g_ctrl);
    PROF_END(a, isr0);
}

void pit0_ch1_isr(void)                 // 定时器通道 1 周期中断服务函数（10ms 慢速任务）
{
    /* 上位机收发统一 30ms 节拍：10ms 分频 3 */
    static uint8 link_div = 0;

    pit_isr_flag_clear(PIT_CH1);

    /* 启动按键：10ms 一拍，连续 KEY_DEBOUNCE_TICKS 拍低电平才判按下，最高优先级发车入口。
     * 上电后必须先见到高电平（key_armed）才允许识别，避免上电瞬间误发车；
     * 松开复位，按住期间只发一次车；按下即解锁所有指令，可打断 0x02 停车时序 */
    {
        static uint8 key_armed = 0, key_cnt = 0, key_latched = 0;
        CarControl_t *kc = control_get_state();

        if(gpio_get_level(KEY_START_PIN))
        {
            key_armed   = 1;
            key_cnt     = 0;
            key_latched = 0;
        }
        else if(key_armed && kc)
        {
            if(++key_cnt >= KEY_DEBOUNCE_TICKS && !key_latched)
            {
                key_latched = 1;
                control_start(kc, KEY_START_SPEED);
            }
        }
    }

    if(++link_div >= LINK_PERIOD_DIV)
    {
        link_div = 0;

        /* 接收：解析上位机 0x01/0x02/0x06 指令 */
        wireless_task();

        /* 握手超时判断 */
        link_task();

        /* 上报：0x10 姿态 + 0x11 轮速里程（0x02 普通停车不再回报） */
        link_telemetry();
    }

    /* VOFA 遥测发送（无线调试通道，仍 10ms） */
    vofa_task();

    /* 屏幕已挪到主循环轮询，CH1 只留串口/遥测 */
}

void pit0_ch2_isr(void)                 // 定时器通道 2 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH2);

}

void pit0_ch10_isr(void)                // 定时器通道 10 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH10);

}

void pit0_ch11_isr(void)                // 定时器通道 11 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH11);

}

void pit0_ch12_isr(void)                // 定时器通道 12 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH12);

}

void pit0_ch13_isr(void)                // 定时器通道 13 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH13);

}

void pit0_ch14_isr(void)                // 定时器通道 14 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH14);

}

void pit0_ch15_isr(void)                // 定时器通道 15 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH15);

}

void pit0_ch16_isr(void)                // 定时器通道 16 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH16);

}

void pit0_ch17_isr(void)                // 定时器通道 17 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH17);

}

void pit0_ch18_isr(void)                // 定时器通道 18 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH18);

}

void pit0_ch19_isr(void)                // 定时器通道 19 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH19);

}

void pit0_ch20_isr(void)                // 定时器通道 20 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH20);

}

void pit0_ch21_isr(void)                // 定时器通道 21 周期中断服务函数
{
    pit_isr_flag_clear(PIT_CH21);

}
// **************************** PIT中断函数 ****************************


// **************************** 串口中断函数 ****************************
// 串口0默认作为调试串口
void uart0_isr(void)
{

}

void uart1_isr(void)                    // 串口1接收中断 —— VOFA 无线串口（SCB5）
{
    volatile stc_SCB_t *scb = get_scb_module(UART_1);
    uint32 intr = Cy_SCB_GetRxInterruptStatusMasked(scb);

    if(intr & CY_SCB_UART_RX_NOT_EMPTY)
    {
        Cy_SCB_ClearRxInterrupt(scb, CY_SCB_UART_RX_NOT_EMPTY);
        while(Cy_SCB_GetNumInRxFifo(scb) > 0)
        {
            cm_uart2_rx_push((uint8)Cy_SCB_ReadRxFifo(scb));    // 字节送入 vofa.c 环形缓冲
        }
    }
}

void uart2_isr(void)
{

}

void uart3_isr(void)
{

}

void uart4_isr(void)                    // 串口4接收中断 —— 香橙派有线链路 H5（P14_0/P14_1）
{
    volatile stc_SCB_t *scb = get_scb_module(UART_4);
    uint32 intr = Cy_SCB_GetRxInterruptStatusMasked(scb);

    if(intr & CY_SCB_UART_RX_NOT_EMPTY)
    {
        Cy_SCB_ClearRxInterrupt(scb, CY_SCB_UART_RX_NOT_EMPTY);
        while(Cy_SCB_GetNumInRxFifo(scb) > 0)
        {
            cm_uart4_rx_push((uint8)Cy_SCB_ReadRxFifo(scb));    // 字节送入 vofa.c UART4 环形缓冲
        }
    }
}

void uart5_isr(void)
{

}

void uart6_isr(void)
{

}
// **************************** 串口中断函数 ****************************

// **************************** 外部中断函数 ****************************
void gpio_0_exti_isr(void)              // 外部 GPIO_0 中断服务函数
{

}

void gpio_1_exti_isr(void)              // 外部 GPIO_1 中断服务函数
{

}

void gpio_2_exti_isr(void)              // 外部 GPIO_2 中断服务函数
{

}

void gpio_3_exti_isr(void)              // 外部 GPIO_3 中断服务函数
{

}

void gpio_4_exti_isr(void)              // 外部 GPIO_4 中断服务函数
{

}

void gpio_5_exti_isr(void)              // 外部 GPIO_5 中断服务函数
{

}

void gpio_6_exti_isr(void)              // 外部 GPIO_6 中断服务函数
{

}

void gpio_7_exti_isr(void)              // 外部 GPIO_7 中断服务函数
{

}

void gpio_8_exti_isr(void)              // 外部 GPIO_8 中断服务函数
{

}

void gpio_9_exti_isr(void)              // 外部 GPIO_9 中断服务函数
{

}

void gpio_10_exti_isr(void)             // 外部 GPIO_10 中断服务函数
{

}

void gpio_11_exti_isr(void)             // 外部 GPIO_11 中断服务函数
{

}

void gpio_12_exti_isr(void)             // 外部 GPIO_12 中断服务函数
{

}

void gpio_13_exti_isr(void)             // 外部 GPIO_13 中断服务函数
{

}

void gpio_14_exti_isr(void)             // 外部 GPIO_14 中断服务函数
{

}

void gpio_15_exti_isr(void)             // 外部 GPIO_15 中断服务函数
{

}

void gpio_16_exti_isr(void)             // 外部 GPIO_16 中断服务函数
{

}

void gpio_17_exti_isr(void)             // 外部 GPIO_17 中断服务函数
{

}

void gpio_18_exti_isr(void)             // 外部 GPIO_18 中断服务函数
{

}

void gpio_19_exti_isr(void)             // 外部 GPIO_19 中断服务函数
{

}

void gpio_20_exti_isr(void)             // 外部 GPIO_20 中断服务函数
{

}

void gpio_21_exti_isr(void)             // 外部 GPIO_21 中断服务函数
{

}

void gpio_22_exti_isr(void)             // 外部 GPIO_22 中断服务函数
{

}

void gpio_23_exti_isr(void)             // 外部 GPIO_23 中断服务函数
{

}
// **************************** 外部中断函数 ****************************
