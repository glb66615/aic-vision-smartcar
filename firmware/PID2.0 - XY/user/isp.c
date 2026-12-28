#include "isp.h"
#include "contro.h"
#include "link.h"
#include "zf_common_headfile.h"

/* 各显示行的 y 坐标（8x16 字体，行距 24） */
#define ISP_Y_LINK              8
#define ISP_Y_L_DIR             40
#define ISP_Y_R_DIR             64
#define ISP_Y_L_TOTAL_LABEL     100
#define ISP_Y_L_TOTAL_VALUE     124
#define ISP_Y_R_TOTAL_LABEL     168
#define ISP_Y_R_TOTAL_VALUE     192
#define ISP_Y_L_SPD             232
#define ISP_Y_R_SPD             256
#define ISP_Y_YAW               296

/* main_cm7_0.c 中维护的上电置零偏航角（度） */
extern volatile float g_yaw_disp;


void isp_init(void)
{
    ips200_init(ISP_IPS_TYPE);                   /* 必须最先初始化 */
    ips200_set_dir(IPS200_PORTAIT);              /* 再设方向 */
    ips200_set_font(IPS200_8X16_FONT);           /* 再设字体 */
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);/* 再设颜色 */
    ips200_clear();                              /* 最后清屏 */
}


void isp_task(void)
{
    CarControl_t *c = control_get_state();
    uint8 hs;
    if(!c) return;

    /* 链路状态（握手）+ 运行状态：RUN=行驶中  STOP=待发车 */
    hs = link_hs_state();
    ips200_show_string(8, ISP_Y_LINK, "LINK:");
    if(hs == LINK_HS_READY)      ips200_show_string(56, ISP_Y_LINK, "OK  ");
    else if(hs == LINK_HS_FAIL)  ips200_show_string(56, ISP_Y_LINK, "FAIL");
    else                         ips200_show_string(56, ISP_Y_LINK, "WAIT");
    if(g_car_started)            ips200_show_string(112, ISP_Y_LINK, "RUN ");
    else                         ips200_show_string(112, ISP_Y_LINK, "STOP");

    /* 方向 */
    ips200_show_string(8,  ISP_Y_L_DIR, "L DIR:");
    ips200_show_string(88, ISP_Y_L_DIR, c->enc.pulse_l > 0 ? "FWD " : (c->enc.pulse_l < 0 ? "REV " : "STOP"));
    ips200_show_string(8,  ISP_Y_R_DIR, "R DIR:");
    ips200_show_string(88, ISP_Y_R_DIR, c->enc.pulse_r > 0 ? "FWD " : (c->enc.pulse_r < 0 ? "REV " : "STOP"));

    /* 累积脉冲 */
    ips200_show_string(8, ISP_Y_L_TOTAL_LABEL, "L TOTAL:");
    ips200_show_int   (8, ISP_Y_L_TOTAL_VALUE, c->enc.total_l, 10);
    ips200_show_string(8, ISP_Y_R_TOTAL_LABEL, "R TOTAL:");
    ips200_show_int   (8, ISP_Y_R_TOTAL_VALUE, c->enc.total_r, 10);

    /* 速度 */
    ips200_show_string(8,  ISP_Y_L_SPD, "L SPD:");
    ips200_show_float (88, ISP_Y_L_SPD, c->enc.speed_l, 3, 1);
    ips200_show_string(8,  ISP_Y_R_SPD, "R SPD:");
    ips200_show_float (88, ISP_Y_R_SPD, c->enc.speed_r, 3, 1);

    /* 偏航角 */
    ips200_show_string(8,  ISP_Y_YAW, "YAW:");
    ips200_show_float (88, ISP_Y_YAW, g_yaw_disp, 3, 1);
}
