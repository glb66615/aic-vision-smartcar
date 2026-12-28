#ifndef PID_H
#define PID_H
#include "zf_common_headfile.h"


typedef struct {
    float kp;             
    float ki;              
    float kd;               
    float out_limit;       /* 输出硬限幅 */
    float i_limit;         /* 积分项限幅（防积分饱和） */
    float last_error;       
    float out_p;           
    float out_i;            
    float out_d;
    float out;              
} PID_t;


/* i_limit = 积分限幅（±值），一般设为 out_limit 的 0.5~0.8 */
void  pid_init(PID_t *pid, float kp, float ki, float kd, float out_limit, float i_limit);


float pid_inc(PID_t *pid, float error);

/* 单步计算，D 项由调用方给出（如陀螺角速度，避免误差微分的噪声）
 * d_term 直接计入输出：out = out_p + out_i + d_term */
float pid_step(PID_t *pid, float error, float d_term);

#endif
