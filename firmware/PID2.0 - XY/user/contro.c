#include "contro.h"
#include "zf_common_headfile.h"
#include "zf_driver_pwm.h"
#include "zf_driver_gpio.h"
#include "zf_driver_encoder.h"
#include "param.h"
#include <math.h>

/* 角度回卷到 (-180, 180] */
static float wrap180(float d)
{
    while(d >  180.0f) d -= 360.0f;
    while(d < -180.0f) d += 360.0f;
    return d;
}

/* 发车状态：0=未发车（上位机速度/方向命令被拒绝），1=已发车
 * 按键为最高优先级发车入口；0x02 停车后保持400ms自动恢复，0x03 终点只能按键复位 */
uint8 g_car_started = 0;

/* ============================================================
 * 舵机归一化命令 → PWM 脉宽 (us)
 * servo_cmd ∈ [-100, +100]  →  [SERVO_RIGHT_US, SERVO_LEFT_US]
 * 安装方向反了换 param.h 里的 SERVO_LEFT_US / SERVO_RIGHT_US
 * ============================================================ */
static uint16 servo_cmd_to_pwm(int16 servo_cmd)
{
    float ratio = (float)servo_cmd / 100.0f;
    uint16 pwm = (uint16)(SERVO_CENTER_US + ratio * 0.5f * (SERVO_LEFT_US - SERVO_RIGHT_US));
    if(pwm < SERVO_RIGHT_US) pwm = SERVO_RIGHT_US;
    if(pwm > SERVO_LEFT_US)  pwm = SERVO_LEFT_US;
    return pwm;
}

/* ============================================================
 * 差速补偿：舵机打角越大，内轮目标速度越低
 * ============================================================ */
static void calc_target_speeds(CarControl_t *ctrl, float *tgt_l, float *tgt_r)
{
    float base = ctrl->target_speed;
    float diff_ratio = DIFF_COMP_FACTOR * fabsf((float)ctrl->out.servo_cmd) / 100.0f;

    if(ctrl->out.servo_cmd >= 0) {
        *tgt_l = base * (1.0f - diff_ratio);     /* 左打 → 左轮内轮，减速 */
        *tgt_r = base;
    } else {
        *tgt_l = base;
        *tgt_r = base * (1.0f - diff_ratio);     /* 右打 → 右轮内轮，减速 */
    }
}


/* ============================================================
 * 全局单实例指针（供 vofa 等模块只读访问）
 * ============================================================ */
static CarControl_t *s_ctrl_ptr = NULL;
CarControl_t* control_get_state(void) { return s_ctrl_ptr; }


/* ============================================================
 * 公共接口
 * ============================================================ */

void control_init(CarControl_t *ctrl, float target_speed)
{
    if(!ctrl) return;
    s_ctrl_ptr = ctrl;

    /* 硬件 */
    motor_init();
    servo_init();
    encoder_init();

    /* 速度环 × 2：out ±100, i_limit ±60 */
    pid_init(&ctrl->spd_pid_l, SPD_KP, SPD_KI, SPD_KD, SPD_OUT_LIM, SPD_I_LIM);
    pid_init(&ctrl->spd_pid_r, SPD_KP, SPD_KI, SPD_KD, SPD_OUT_LIM, SPD_I_LIM);
    /* 内环（航向）：out ±100, i_limit ±50 */
    pid_init(&ctrl->dir_pid,   DIR_KP, DIR_KI, DIR_KD, DIR_OUT_LIM, DIR_I_LIM);
    /* 外环（视觉位置）：输出目标航向偏置(度) */
    pid_init(&ctrl->pos_pid,   POS_KP, POS_KI, POS_KD, POS_OUT_LIM, POS_I_LIM);

    ctrl->spd_kf_l      = SPD_KFF_L;
    ctrl->spd_kf_r      = SPD_KFF_R;
    ctrl->target_speed  = target_speed;
    ctrl->track_error   = 0.0f;
    ctrl->yaw_error     = 0.0f;
    ctrl->yaw_target    = 0.0f;
    ctrl->yaw_steer_en  = 0;    /* 上电默认关闭航向环（无发车），舵机保持中位；发车瞬间在 control_set_target 中自动打开 */
    ctrl->yaw_now       = 0.0f;
    ctrl->yaw_rate      = 0.0f;
    ctrl->yaw_rate_kd   = YAW_RATE_KD;   /* 内环 D，线上用 kdr 调 */
    ctrl->imu_ready     = 0;    /* IMU 校准完成前走单环兜底 */
    ctrl->yaw_base      = 0.0f;
    ctrl->yaw_target_vision = 0.0f;
    ctrl->hold_mode     = 0;
    ctrl->turn_done_cnt = 0;
    ctrl->turn_tick     = 0;
    ctrl->outer_div     = 0;
    ctrl->track_active  = 0;
    ctrl->stop_state       = STOP_SEQ_IDLE;
    ctrl->stop_ticks       = 0;
    ctrl->stop_hold_ticks  = 0;
    ctrl->brake_dir        = 0.0f;
    ctrl->resume_speed     = target_speed;
    ctrl->startup_ticks    = 0;
    ctrl->finished         = 0;

    ctrl->enc.pulse_l   = 0;
    ctrl->enc.pulse_r   = 0;
    ctrl->enc.speed_l   = 0.0f;
    ctrl->enc.speed_r   = 0.0f;

    ctrl->out.motor_l_pwm  = 0.0f;
    ctrl->out.motor_r_pwm  = 0.0f;
    ctrl->out.servo_cmd    = 0;
    ctrl->out.servo_pwm_us = SERVO_CENTER_US;

    servo_pwm_set(SERVO_CENTER_US);
    motor_pwm_set(0.0f, 0.0f);
}


void control_set_target(CarControl_t *ctrl, float target)
{
    uint8 was_stopped;
    if(!ctrl) return;

    was_stopped = (fabsf(ctrl->target_speed) < 0.5f) ? 1 : 0;

    /* 限幅到 ±100 */
    if(target >  MOTOR_CMD_MAX) target =  MOTOR_CMD_MAX;
    if(target < -MOTOR_CMD_MAX) target = -MOTOR_CMD_MAX;
    ctrl->target_speed = target;

    if(fabsf(target) >= 0.5f)
    {
        ctrl->yaw_steer_en = 1;             /* 恢复串级航向环 */
        if(was_stopped)
        {
            /* 起步：以当前航向为基准，外环从零开始，避免沿用车停前的目标角 */
            ctrl->hold_mode          = 0;
            ctrl->turn_done_cnt      = 0;
            ctrl->turn_tick          = 0;
            ctrl->yaw_base           = ctrl->yaw_now;
            ctrl->yaw_target_vision  = 0.0f;
            ctrl->pos_pid.out_i      = 0.0f;
            ctrl->outer_div          = 0;
        }
    }
}


void control_start(CarControl_t *ctrl, float target)
{
    if(!ctrl) return;

    /* 发车入口：按键优先级最高，0x02 保持结束也走这里。
     * 中止停车整动作、解除终点锁存，先给100ms开环死区输出，随后解锁所有指令。
     * 注意：这里不改 target 的符号，target=+7 就是前进 7，与行车方向同一套 */
    ctrl->finished         = 0;
    ctrl->stop_state       = STOP_SEQ_IDLE;
    ctrl->stop_ticks       = 0;
    ctrl->stop_hold_ticks  = 0;
    ctrl->startup_ticks    = STARTUP_OPEN_LOOP_TICKS;
    g_car_started          = 1;
    control_set_target(ctrl, target);
}


void control_set_track_error(CarControl_t *ctrl, float error)
{
    if(!ctrl) return;
    if(error >  100.0f) error =  100.0f;
    if(error < -100.0f) error = -100.0f;
    ctrl->track_error = error;
}


void control_set_track_active(CarControl_t *ctrl, uint8 active)
{
    if(!ctrl) return;
    active = active ? 1 : 0;

    /* 视觉失效（超时/停车）：以当前航向为新基准并清掉视觉偏置，
     * 否则会继续追最后一帧算出的目标角，表现为"丢线后自己打方向" */
    if(ctrl->track_active && !active)
    {
        ctrl->yaw_base          = ctrl->yaw_now;
        ctrl->yaw_target_vision = 0.0f;
        ctrl->pos_pid.out_i     = 0.0f;
        ctrl->pos_pid.last_error = 0.0f;
        ctrl->outer_div         = 0;
    }
    ctrl->track_active = active;
}


void control_set_attitude(CarControl_t *ctrl, float yaw_now, float yaw_rate, uint8 imu_ready)
{
    if(!ctrl) return;
    ctrl->yaw_now   = yaw_now;
    ctrl->yaw_rate  = yaw_rate;
    ctrl->imu_ready = imu_ready;
}


void control_yaw_steer(CarControl_t *ctrl, float target_deg)
{
    if(!ctrl) return;
    ctrl->yaw_target     = target_deg;
    ctrl->yaw_steer_en   = 1;
    ctrl->hold_mode      = 1;      /* 外环冻结，只追绝对目标角 */
    ctrl->turn_done_cnt  = 0;
    ctrl->turn_tick      = 0;
}


void control_yaw_steer_off(CarControl_t *ctrl)
{
    if(!ctrl) return;
    ctrl->yaw_steer_en = 0;
    ctrl->hold_mode    = 0;
}


/* ============================================================
 * 0x02 普通停车：一次性完整动作的入口
 * 只在这里"上膛"，真正的输出由 stop_seq_update() 按 BRAKE→HOLD→IDLE 推进
 * 重复触发（上位机重发/重传）由调用方先看 stop_state 挡掉，见 link.c
 * ============================================================ */
void control_stop(CarControl_t *ctrl)
{
    float sp;

    if(!ctrl) return;
    if(!g_car_started) return;              /* 未发车：不允许任何电机动作 */

    /* 保存停车前速度：保持结束后按原方向自动恢复；速度过低则用按键发车速度 */
    ctrl->resume_speed = (fabsf(ctrl->target_speed) >= 0.5f) ? ctrl->target_speed : KEY_START_SPEED;

    /* 反打方向：优先取轮速方向，低速时沿用停车前的指令方向。
     * 与行车方向同一套符号：target=+7 → 前进 → 反打输出为负（反转） */
    sp = (ctrl->enc.speed_l + ctrl->enc.speed_r) * 0.5f;
    if(fabsf(sp) > STOP_SPEED_EPS) ctrl->brake_dir = (sp > 0.0f) ? 1.0f : -1.0f;
    else                           ctrl->brake_dir = (ctrl->target_speed >= 0.0f) ? 1.0f : -1.0f;

    /* 整动作上膛：反打拍数 + 保持拍数 + 状态 */
    ctrl->stop_ticks       = STOP_BRAKE_TICKS;
    ctrl->stop_hold_ticks  = STOP_HOLD_TICKS;
    ctrl->stop_state       = STOP_SEQ_BRAKE;

    ctrl->startup_ticks    = 0;
    ctrl->target_speed     = 0.0f;
    ctrl->yaw_steer_en     = 0;    /* 停车同时退出航向转向 */
    ctrl->hold_mode        = 0;
    ctrl->turn_done_cnt    = 0;
    ctrl->turn_tick        = 0;
    ctrl->yaw_target_vision = 0.0f;
    ctrl->yaw_base         = ctrl->yaw_now;   /* 以停车航向为下次起步基准 */
    ctrl->outer_div        = 0;               /* 停车清零外环分频，发车后从 0 重新计 */
    ctrl->out.motor_l_pwm  = 0.0f;
    ctrl->out.motor_r_pwm  = 0.0f;
    ctrl->out.servo_cmd    = 0;
    ctrl->out.servo_pwm_us = SERVO_CENTER_US;
    /* 重置积分，防止恢复时饱和 */
    ctrl->spd_pid_l.out_i  = 0;
    ctrl->spd_pid_r.out_i  = 0;
    ctrl->dir_pid.out_i    = 0;
    ctrl->pos_pid.out_i    = 0;
    /* 清上一拍误差，防止恢复瞬间 D 项按停车前的旧误差突跳 */
    ctrl->spd_pid_l.last_error = 0.0f;
    ctrl->spd_pid_r.last_error = 0.0f;
    ctrl->dir_pid.last_error   = 0.0f;
    ctrl->pos_pid.last_error   = 0.0f;

    motor_pwm_set(0.0f, 0.0f);
    servo_pwm_set(SERVO_CENTER_US);
}


/* 终点停死：复用停车整动作的停车前处理，但不保持、不自动恢复，
 * 按当前速度反打（上限 STOP_BRAKE_MAX_TICKS，停稳可提前收手）并锁存 finished */
void control_finish(CarControl_t *ctrl)
{
    float sp;

    if(!ctrl) return;

    control_stop(ctrl);

    /* 终点不复用普通停车的 400ms 保持与自动恢复 */
    ctrl->stop_hold_ticks = 0;
    ctrl->startup_ticks   = 0;

    sp = (ctrl->enc.speed_l + ctrl->enc.speed_r) * 0.5f;

    if(fabsf(sp) > STOP_SPEED_EPS)
    {
        ctrl->brake_dir  = (sp > 0.0f) ? 1.0f : -1.0f;
        ctrl->stop_ticks = STOP_BRAKE_MAX_TICKS;
        ctrl->stop_state = STOP_SEQ_BRAKE;
    }
    else
    {
        ctrl->stop_ticks = 0;
        ctrl->stop_state = STOP_SEQ_IDLE;
    }

    ctrl->finished = 1;                 /* 锁存：只有按键复位能清 */
}


/* ============================================================
 * 停车整动作状态机：反打 → 零输出保持 → 自动恢复发车
 * 返回 1 = 本拍电机输出由停车动作接管，control_update 直接返回
 * 返回 0 = 无停车动作，交回正常控制
 * ============================================================ */
static uint8 stop_seq_update(CarControl_t *ctrl)
{
    float b, v;

    switch(ctrl->stop_state)
    {
        case STOP_SEQ_BRAKE:
            v = (ctrl->enc.speed_l + ctrl->enc.speed_r) * 0.5f;

            /* 终点：真停稳就提前收手；普通停车固定跑满反打拍数 */
            if(ctrl->finished && fabsf(v) <= STOP_SPEED_EPS)
            {
                ctrl->stop_ticks = 0;
                ctrl->stop_state = STOP_SEQ_IDLE;
                ctrl->out.motor_l_pwm = 0.0f;
                ctrl->out.motor_r_pwm = 0.0f;
                motor_pwm_set(0.0f, 0.0f);
                break;
            }

            /* 反打 = 与停车前运动方向相反的恒定占空比 */
            b = -ctrl->brake_dir * STOP_BRAKE_DUTY;
            ctrl->out.motor_l_pwm = b;
            ctrl->out.motor_r_pwm = b;
            motor_pwm_set(b, b);

            if(ctrl->stop_ticks > 0)
            {
                if(--ctrl->stop_ticks == 0)
                {
                    ctrl->stop_state = (ctrl->stop_hold_ticks > 0) ? STOP_SEQ_HOLD : STOP_SEQ_IDLE;
                }
            }
            else ctrl->stop_state = STOP_SEQ_IDLE;
            break;

        case STOP_SEQ_HOLD:
            ctrl->out.motor_l_pwm  = 0.0f;
            ctrl->out.motor_r_pwm  = 0.0f;
            ctrl->out.servo_cmd    = 0;
            ctrl->out.servo_pwm_us = SERVO_CENTER_US;
            ctrl->yaw_error        = 0.0f;
            motor_pwm_set(0.0f, 0.0f);
            servo_pwm_set(SERVO_CENTER_US);

            if(ctrl->stop_hold_ticks == 0)
            {
                /* 保持拍数为 0 说明本次动作不需要保持，直接结束（终点） */
                ctrl->stop_state = STOP_SEQ_IDLE;
            }
            else if(--ctrl->stop_hold_ticks == 0)
            {
                /* 整动作收尾：按停车前的速度和方向自动恢复发车；
                 * control_start 内部会把 stop_state 清回 IDLE，动作到此结束 */
                control_start(ctrl, ctrl->resume_speed);
            }
            break;

        default:
            ctrl->stop_state = STOP_SEQ_IDLE;
            return 0;
    }

    return 1;
}


/* ============================================================
 * 主控制循环：一个控制周期调用一次
 * ============================================================ */

void control_update(CarControl_t *ctrl)
{
    if(!ctrl) return;

    /* 0. 总安全开关 */
#if CONTROL_ENABLE == 0
    (void)ctrl;
    return;
#else

    /* 1. 方向环（串级）
     *    外环：视觉/上位机偏差 → 目标航向偏置(度)，每 OUTER_PERIOD_DIV 拍更新(60ms)
     *    内环：航向误差 → 舵机，每拍(10ms)，D 项取陀螺角速度
     *    兜底：IMU 未就绪 或 yaw_steer_en=0 时退回单环（偏差直连舵机） */
    float err = ctrl->track_error;
    float dir_out;
    float tgt_l, tgt_r;
    float pwm_l, pwm_r;
    int16 cmd;

    /* 0. 停车整动作优先接管：反打 → 零输出保持 → 自动恢复发车
     *    （0x02 普通停车 / 0x03 终点停死共用同一个状态机，见 stop_seq_update）
     *    返回 1 表示本拍电机输出已由停车动作决定，控制环不参与；
     *    动作结束（恢复发车）后下一拍起返回 0，交回正常控制，不挡输出 */
    if(stop_seq_update(ctrl)) return;

    /* 门控：未按键发车、终点已锁存、或目标速度为 0 时，方向环与舵机全部冻结，
     * 舵机锁定中位不动。避免静置时视觉残差 / 陀螺零漂经方向环产生小幅打角 */
    if(!g_car_started || ctrl->finished || fabsf(ctrl->target_speed) < 0.5f)
    {
        ctrl->out.motor_l_pwm    = 0.0f;
        ctrl->out.motor_r_pwm    = 0.0f;
        ctrl->out.servo_cmd      = 0;
        ctrl->out.servo_pwm_us   = SERVO_CENTER_US;
        ctrl->yaw_error          = 0.0f;
        ctrl->yaw_target_vision  = 0.0f;
        /* 清方向环积分与旧误差，发车瞬间不带着静止时的残差跳变 */
        ctrl->dir_pid.out_i      = 0.0f;
        ctrl->dir_pid.last_error = 0.0f;
        ctrl->pos_pid.out_i      = 0.0f;
        ctrl->pos_pid.last_error = 0.0f;
        /* 速度环同理：停车期间积分冻结，起步时不能带着旧积分冲一下 */
        ctrl->spd_pid_l.out_i      = 0.0f;
        ctrl->spd_pid_r.out_i      = 0.0f;
        ctrl->spd_pid_l.last_error = 0.0f;
        ctrl->spd_pid_r.last_error = 0.0f;
        motor_pwm_set(0.0f, 0.0f);
        servo_pwm_set(SERVO_CENTER_US);
        return;
    }

#if TRACK_ERROR_INVERT
    err = -err;
#endif

    if(ctrl->yaw_steer_en && ctrl->imu_ready && YAW_CASCADE_ENABLE)
    {
        float ye;

        if(ctrl->hold_mode)
        {
            /* 定角转弯/航向保持：外环冻结，直接追绝对目标角 */
            ye = wrap180(ctrl->yaw_target - ctrl->yaw_now);

            if(fabsf(ye) < YAW_TURN_DONE_DEG)
            {
                if(ctrl->turn_done_cnt < YAW_TURN_DONE_CNT) ctrl->turn_done_cnt++;
            }
            else ctrl->turn_done_cnt = 0;

            if(ctrl->turn_tick < YAW_TURN_TIMEOUT_TICKS) ctrl->turn_tick++;

            if(ctrl->turn_done_cnt >= YAW_TURN_DONE_CNT ||
               ctrl->turn_tick    >= YAW_TURN_TIMEOUT_TICKS)
            {
                /* 到位/超时：退出定角，回串级；以当前航向为新基准 */
                ctrl->hold_mode         = 0;
                ctrl->turn_done_cnt     = 0;
                ctrl->turn_tick         = 0;
                ctrl->yaw_base          = ctrl->yaw_now;
                ctrl->yaw_target_vision = 0.0f;
                ctrl->pos_pid.out_i     = 0.0f;
                ye = 0.0f;
            }
        }
        else
        {
            /* 外环：只在车动起来时更新，停车时不积累目标角 */
            if(fabsf(ctrl->target_speed) >= 0.5f &&
               ++ctrl->outer_div >= OUTER_PERIOD_DIV)
            {
                float e = err;
                ctrl->outer_div = 0;

                if(e > -TRACK_DEADBAND && e < TRACK_DEADBAND) e = 0.0f;

                {
                    float raw = pid_inc(&ctrl->pos_pid, e);
                    ctrl->yaw_target_vision = POS_INVERT ? -raw : raw;
                }

                /* 视觉接管时基准直接对齐当前航向：
                 * 视觉偏置是"相对当前航向"的增量；若基准锁死在上电航向，
                 * 弯道转过 45° 后内环会拼命往回拉，与视觉偏置对抗 → 左右摆 */
                if(ctrl->track_active) ctrl->yaw_base = ctrl->yaw_now;
            }
            ye = wrap180(ctrl->yaw_base + ctrl->yaw_target_vision - ctrl->yaw_now);
        }

        /* 内环航向死区：|角误差| < YAW_DEADBAND_DEG 时不做舵机控制，输出回中 */
        if(ye > -YAW_DEADBAND_DEG && ye < YAW_DEADBAND_DEG)
        {
            ye = 0.0f;
            ctrl->dir_pid.out_i      = 0.0f;    /* 死区内不积积分 */
            ctrl->dir_pid.last_error = 0.0f;    /* 出死区不突变 */
            dir_out = 0.0f;
        }
        else
        {
            /* 内环：度 → ±100 归一化；D 项 = -YAW_RATE_KD × 角速度(归一化/秒) */
            float in   = ye * (100.0f / YAW_FULL_SCALE_DEG);
            float rate = ctrl->yaw_rate * (100.0f / YAW_FULL_SCALE_DEG);

            if(in >  100.0f) in =  100.0f;
            if(in < -100.0f) in = -100.0f;
#if YAW_INVERT
            in   = -in;
            rate = -rate;
#endif
            dir_out = pid_step(&ctrl->dir_pid, in, -ctrl->yaw_rate_kd * rate);
        }

        ctrl->yaw_error = ye;
    }
    else
    {
        /* 单环兜底：IMU 未校准 / 显式关闭航向环时，偏差直连舵机 */
        ctrl->yaw_error = 0.0f;
        dir_out = pid_inc(&ctrl->dir_pid, err);
    }

    cmd = (int16)dir_out;
    if(cmd >  SERVO_CMD_MAX) cmd =  SERVO_CMD_MAX;
    if(cmd <  SERVO_CMD_MIN) cmd =  SERVO_CMD_MIN;
    ctrl->out.servo_cmd    = cmd;
    ctrl->out.servo_pwm_us = servo_cmd_to_pwm(cmd);

    /* 按键发车的最初100ms：方向环正常工作，双电机固定开环死区输出，
     * 速度环暂不更新，避免启动阶段积分累计 */
    if(ctrl->startup_ticks)
    {
        float startup = (ctrl->target_speed >= 0.0f) ? MOTOR_CMD_DEADZONE : -MOTOR_CMD_DEADZONE;
        ctrl->out.motor_l_pwm = startup;
        ctrl->out.motor_r_pwm = startup;
        motor_pwm_set(startup, startup);
        servo_pwm_set(ctrl->out.servo_pwm_us);
        ctrl->startup_ticks--;
        return;
    }

    /* 2. 差速补偿 → 左右轮目标速度（归一化 -100~+100）
     *    目标速度为 0 的情况已在函数入口门控里直接返回 */
    calc_target_speeds(ctrl, &tgt_l, &tgt_r);

    /* 3. 速度已在 encoder_read 中完成归一化 [-100, +100]，这里直接用 */

    /* 4. 速度环：前馈(左右独立 spd_kf_*目标) + 共用PI(偏差) → 电机命令
     *    前馈承担基础出力并吸收批次差异，PI 只修正残差 */
    pwm_l = ctrl->spd_kf_l * tgt_l + pid_inc(&ctrl->spd_pid_l, tgt_l - ctrl->enc.speed_l);
    pwm_r = ctrl->spd_kf_r * tgt_r + pid_inc(&ctrl->spd_pid_r, tgt_r - ctrl->enc.speed_r);

    /* 6. 电机批次差异补偿（乘法系数） */
    pwm_l *= MOTOR_L_SCALE;
    pwm_r *= MOTOR_R_SCALE;

    /* 前馈+PI 合成后可能超出 ±MOTOR_CMD_MAX，统一限幅保护 PWM 占空比映射 */
    if(pwm_l >  MOTOR_CMD_MAX) pwm_l =  MOTOR_CMD_MAX;
    if(pwm_l < -MOTOR_CMD_MAX) pwm_l = -MOTOR_CMD_MAX;
    if(pwm_r >  MOTOR_CMD_MAX) pwm_r =  MOTOR_CMD_MAX;
    if(pwm_r < -MOTOR_CMD_MAX) pwm_r = -MOTOR_CMD_MAX;

    ctrl->out.motor_l_pwm = pwm_l;   /* 注意：这里是"归一化命令"，不是硬件 PWM 值 */
    ctrl->out.motor_r_pwm = pwm_r;

    /* 8. 输出到硬件层：motor_pwm_set 内部负责 ±100 → 定时器占空比映射 */
    motor_pwm_set(pwm_l, pwm_r);
    servo_pwm_set(ctrl->out.servo_pwm_us);
#endif
}


/* ============================================================
 * 编码器读取 + 速度归一化
 * 在每个控制周期被调用（10ms），读完立即清零（差分法）
 * 正=前进，负=后退。两侧编码器安装方向相反：L 直通，R 取反
 * ============================================================ */
void encoder_read(EncoderState_t *enc)
{
    /* 逐飞正交 get_count 用中值偏移：读数=0x8000-计数，读完自动复位回 0x8000，
     * 禁止再调 encoder_clear_count（它清到 0，会每周期注入 -32768 假脉冲） */
    enc->pulse_l =  encoder_get_count(ENCODER_L_INDEX);
    enc->pulse_r = -encoder_get_count(ENCODER_R_INDEX);

    /* 累积值：每周期脉冲累加，断电前一直有效 */
    enc->total_l += enc->pulse_l;
    enc->total_r += enc->pulse_r;

    /* 速度归一化 [-100, +100]
     * ENCODER_MAX_SPEED = 全速时单控制周期(10ms)的脉冲数 */
    enc->speed_l = (float)enc->pulse_l * 100.0f / ENCODER_MAX_SPEED;
    enc->speed_r = (float)enc->pulse_r * 100.0f / ENCODER_MAX_SPEED;
}


/* ============================================================
 * 电机硬件初始化
 * ============================================================ */
void motor_init(void)
{
    /* PWM 通道 —— 占空比初始 0，频率 10kHz */
    pwm_init(MOTOR_L_PWM_CH, MOTOR_PWM_FREQ, 0);
    pwm_init(MOTOR_R_PWM_CH, MOTOR_PWM_FREQ, 0);

    /* 方向脚 GPIO —— 推挽输出，初始低电平 */
    gpio_init(MOTOR_L_DIR_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(MOTOR_R_DIR_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
}


/* ============================================================
 * 舵机硬件初始化
 * 逐飞 pwm_init 在 50Hz 下会自动选 DIVBY_4，period=39999 不溢出
 * ============================================================ */
void servo_init(void)
{
    /* 50Hz，上电即输出中位 1500us（duty = us/2）
     * 注意：舵机信号线绝不允许直流拉高（舵机会打满顶住） */
    pwm_init(SERVO_PWM_CH, 50, SERVO_CENTER_US / 2);
}


/* ============================================================
 * 舵机 PWM 输出 —— us 脉宽 → duty（2us/duty）
 * ============================================================ */
void servo_pwm_set(uint16 pwm_us)
{
    if(pwm_us < SERVO_RIGHT_US) pwm_us = SERVO_RIGHT_US;
    if(pwm_us > SERVO_LEFT_US)  pwm_us = SERVO_LEFT_US;
    pwm_set_duty(SERVO_PWM_CH, (uint32)pwm_us / 2u);
}


/* ============================================================
 * 编码器硬件初始化
 * AB 相正交解码模式，自动识别方向
 * ============================================================ */
void encoder_init(void)
{
    encoder_quad_init(ENCODER_L_INDEX, ENCODER_L_CH1, ENCODER_L_CH2);
    encoder_quad_init(ENCODER_R_INDEX, ENCODER_R_CH1, ENCODER_R_CH2);
    /* 初始化后计数器为 0，而 get_count 以 0x8000 为中值：
     * 各空读一次把计数器归位到中值，丢弃首个假读数 */
    (void)encoder_get_count(ENCODER_L_INDEX);
    (void)encoder_get_count(ENCODER_R_INDEX);
}


/* ============================================================
 * 电机 PWM 输出 —— 归一化命令 → 硬件 PWM + 方向
 * 输入 motor_l_pwm / motor_r_pwm ∈ [-100.0f, +100.0f]
 * 正 = 正转方向，负 = 反转
 * ============================================================ */
void motor_pwm_set(float motor_l_pwm, float motor_r_pwm)
{
    /* 左电机 */
    if(motor_l_pwm >= 0.0f) {
        gpio_set_level(MOTOR_L_DIR_PIN, GPIO_HIGH);      /* 正转 */
    } else {
        gpio_set_level(MOTOR_L_DIR_PIN, GPIO_LOW);       /* 反转 */
    }
    /* duty = |cmd| / 100 × 10000 = |cmd| × 100 */
    pwm_set_duty(MOTOR_L_PWM_CH, (uint32)(fabsf(motor_l_pwm) * 100.0f));

    /* 右电机（驱动板方向逻辑与左侧相反，实测 m+ 应正转） */
    if(motor_r_pwm >= 0.0f) {
        gpio_set_level(MOTOR_R_DIR_PIN, GPIO_LOW);
    } else {
        gpio_set_level(MOTOR_R_DIR_PIN, GPIO_HIGH);
    }
    pwm_set_duty(MOTOR_R_PWM_CH, (uint32)(fabsf(motor_r_pwm) * 100.0f));
}
