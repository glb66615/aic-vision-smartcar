#include "zf_common_headfile.h"
#include "pid.h"
#include "contro.h"
#include "param.h"
#include "imu_app.h"
#include "vofa.h"
#include "isp.h"
#include "prof.h"

/* ---- 全局控制对象（cm7_0_isr.c 以 extern 引用，禁止加 static） ---- */
CarControl_t  g_ctrl;
imu_sample_t  g_imu_sample;

/* 控制节拍（10ms 加一），供 ISP 等慢速任务做时间基准 */
volatile uint32 g_pit_tick = 0;

/* 偏航角显示值（上电自动置零后的相对角度，度） */
volatile float g_yaw_disp = 0.0f;

/* 中断服务函数全部集中在 cm7_0_isr.c */

int main(void)
{
    /* ---- 基础初始化 ---- */
    clock_init(SYSTEM_CLOCK_250M);
    debug_info_init();

    /* ---- 子系统初始化 ---- */
    /* IMU 姿态初始化 */
    imu_app_init(&g_imu_sample);

    prof_init();    /* DWT 周期计数，Live Watch 读 g_prof */

    /* 控制初始化不在 main 中执行：移到 PIT 首个节拍内完成（见 pit0_ch0_isr），
     * 上电一个控制周期后自动生效，时序由定时器统一调度 */

    /* VOFA 无线串口 UART_1: P04_1(TX) + P04_0(RX), 115200 */
    wireless_init();

    /* IPS200 屏幕：显示编码器累积值与方向 */
    isp_init();

    /* 启动按键：P20_3 上拉输入，按下接地。
     * gpio_init 的 GPI_PULL_UP 被库映射成高阻，这里用 gpio_set_dir 真正打开内部上拉 */
    gpio_init(KEY_START_PIN, GPI, 1, GPI_PULL_UP);
    gpio_set_dir(KEY_START_PIN, GPI, GPI_PULL_UP);

    /* PIT 中断 —— CH0 固定控制周期，CH1 慢速任务（串口/屏幕） */
    pit_ms_init(PIT_CH0, CONTROL_PERIOD_MS);
    pit_ms_init(PIT_CH1, SLOW_TASK_PERIOD_MS);

    /* 中断优先级分层：控制环 2 > 慢速任务 3。
     * 屏幕刷屏期间 CH0 到点可直接抢占，控制拍永远准点；
     * 屏幕 SPI 被切碎无妨，SCB 硬件状态保留，返回后继续传 */
    interrupt_set_priority((IRQn_Type)((uint32)tcpwm_0_interrupts_512_IRQn + (uint32)PIT_CH0), 2);
    interrupt_set_priority((IRQn_Type)((uint32)tcpwm_0_interrupts_512_IRQn + (uint32)PIT_CH1), 3);


    /* ---- 主循环：控制/串口/遥测/按键消抖全部由 PIT 调度，屏幕在此轮询 ---- */
    while(true)
    {
        isp_task();
    }
}
