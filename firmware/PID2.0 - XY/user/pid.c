#include "pid.h"

void pid_init(PID_t *pid, float kp, float ki, float kd, float out_limit, float i_limit)
{
    pid->kp              = kp;
    pid->ki              = ki;
    pid->kd              = kd;
    pid->out_limit       = out_limit;
    pid->i_limit         = i_limit;
    pid->last_error      = 0.0f;
    pid->out_p           = 0.0f;
    pid->out_i           = 0.0f;
    pid->out_d           = 0.0f;
    pid->out             = 0.0f;
}


float pid_inc(PID_t *pid, float error)
{
    pid->out_p = pid->kp * error;

    pid->out_i += pid->ki * error;
    if(pid->out_i >  pid->i_limit) pid->out_i =  pid->i_limit;
    if(pid->out_i < -pid->i_limit) pid->out_i = -pid->i_limit;

    /* 注意：这里 D 项用的是 error - last_error（差分），隐式 dt = 1 个控制周期
     * 如果改 CONTROL_PERIOD_MS，Kd 需要等比缩放：
     *   新Kd = 旧Kd × (新周期 / 旧周期)
     * 例如 5ms→10ms，Kd 减半 */
    pid->out_d = pid->kd * (error - pid->last_error);

    pid->out = pid->out_p + pid->out_i + pid->out_d;
    if(pid->out >  pid->out_limit) pid->out =  pid->out_limit;
    if(pid->out < -pid->out_limit) pid->out = -pid->out_limit;

    pid->last_error = error;

    return pid->out;
}


float pid_step(PID_t *pid, float error, float d_term)
{
    pid->out_p = pid->kp * error;

    pid->out_i += pid->ki * error;
    if(pid->out_i >  pid->i_limit) pid->out_i =  pid->i_limit;
    if(pid->out_i < -pid->i_limit) pid->out_i = -pid->i_limit;

    /* D 项由调用方给出（陀螺角速度），不再对误差做差分 */
    pid->out_d = d_term;

    pid->out = pid->out_p + pid->out_i + pid->out_d;
    if(pid->out >  pid->out_limit) pid->out =  pid->out_limit;
    if(pid->out < -pid->out_limit) pid->out = -pid->out_limit;

    pid->last_error = error;

    return pid->out;
}
