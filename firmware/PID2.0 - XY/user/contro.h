#ifndef CONTRO_H
#define CONTRO_H

#include "zf_common_headfile.h"
#include "pid.h"
#include "param.h"

/* ============================================================
 * 编码器状态
 * pulse_* = 原始脉冲差（用户实现 encoder_read 填入）
 * speed_* = 归一化速度，control_update 自动计算，范围 [-100, +100]
 * ============================================================ */
typedef struct {
    int32 pulse_l;      /* 左编码器本周期原始脉冲（带方向符号） */
    int32 pulse_r;      /* 右编码器本周期原始脉冲 */
    int32 total_l;      /* 左编码器累积脉冲（带符号，正=正转） */
    int32 total_r;      /* 右编码器累积脉冲 */
    float speed_l;      /* 左轮归一化速度 [-100, +100] */
    float speed_r;      /* 右轮归一化速度 [-100, +100] */
} EncoderState_t;

/* ============================================================
 * 控制输出
 * motor_*_pwm 命名沿用，实际语义是"归一化电机命令" [-100, +100]
 * 硬件 PWM 映射在 motor_pwm_set() 内部完成
 * ============================================================ */
typedef struct {
    float motor_l_pwm;      /* 左电机归一化命令 [-100, +100] */
    float motor_r_pwm;      /* 右电机归一化命令 [-100, +100] */
    int16 servo_cmd;        /* 舵机归一化命令 [-100, +100] */
    uint16 servo_pwm_us;    /* 舵机实际 PWM 脉宽 (us) */
} ControlOutput_t;

/* ============================================================
 * 停车整动作状态机（0x02 普通停车 / 0x03 终点停死共用）
 *   IDLE --触发--> BRAKE(反打) --> HOLD(零输出保持) --> 自动恢复发车 --> IDLE
 *                        └--(终点停稳/无保持)--> IDLE
 * 由 stop_seq_update() 单点驱动，IDLE 之外电机输出全由它接管
 * ============================================================ */
#define STOP_SEQ_IDLE   0U      /* 无停车动作，正常控制 */
#define STOP_SEQ_BRAKE  1U      /* 反打：与停车前运动方向相反的恒定占空比 */
#define STOP_SEQ_HOLD   2U      /* 反打后零输出保持，保持结束自动恢复发车并结束动作 */

/* ============================================================
 * 整车控制状态
 * ============================================================ */
typedef struct {
    PID_t spd_pid_l;        /* 左轮速度环 */
    PID_t spd_pid_r;        /* 右轮速度环 */
    PID_t dir_pid;          /* 内环：航向误差 → 舵机，D 项取陀螺角速度 */
    PID_t pos_pid;          /* 外环：视觉偏差 → 目标航向偏置(度)，60ms */
    float spd_kf_l;         /* 左轮速度前馈 [0,1]，输出 = kf*目标 + PI(偏差) */
    float spd_kf_r;         /* 右轮速度前馈 [0,1]，左右独立吸收电机批次差异 */
    float target_speed;     /* 归一化目标速度 [-100, +100] */
    EncoderState_t enc;
    ControlOutput_t out;
    float track_error;      /* 循迹偏差 [-100, +100] */
    float yaw_error;        /* 航向偏差（度，带回卷，control_update 内计算） */
    float yaw_target;       /* 定角转弯的绝对目标航向（度，上电航向为 0 基准） */
    uint8 yaw_steer_en;     /* 1=方向环走航向环（串级/定角），0=单环兜底 */
    float yaw_now;          /* 当前航向（度，isr 每拍写入） */
    float yaw_rate;         /* 陀螺角速度（度/s，isr 每拍写入） */
    float yaw_rate_kd;      /* 内环 D 增益：输出 = -yaw_rate_kd × 角速度(归一化/秒) */
    uint8 imu_ready;        /* IMU 就绪：0 时串级失效，退回单环 */
    float yaw_base;         /* 航向基准：偏差为零时的航向（度） */
    float yaw_target_vision;/* 外环输出：目标航向偏置（度） */
    uint8 hold_mode;        /* 1=定角转弯，外环冻结，直接追 yaw_target */
    uint8 turn_done_cnt;    /* 定角转弯连续到位计数 */
    uint16 turn_tick;       /* 定角转弯计时（拍），超时强制退出 */
    uint8 outer_div;        /* 外环分频计数 */
    uint8 track_active;     /* 1=视觉偏差有效接管中，航向基准对齐当前航向 */
    /* ---- 停车整动作（0x02 普通停车 / 0x03 终点停死共用） ---- */
    uint8  stop_state;      /* STOP_SEQ_*：IDLE 之外由 stop_seq_update 接管电机输出 */
    uint16 stop_ticks;      /* 当前阶段（反打/保持）剩余拍数 */
    uint16 stop_hold_ticks; /* 本次动作的零输出保持拍数；0=不保持、不自动恢复（终点） */
    float  brake_dir;       /* 停车瞬间的运动方向 +1/-1，反打输出取其反向 */
    float  resume_speed;    /* 0x02 前的目标速度，保持结束后按原方向自动恢复 */
    uint8  startup_ticks;   /* 发车后的开环死区输出剩余拍数（按键/自动恢复共用） */
    uint8  finished;        /* 1=已到终点，锁存停死；只能按键复位（0x02 不置此位） */
} CarControl_t;


/* ============================================================
 * 公共接口
 * ============================================================ */

void control_init(CarControl_t *ctrl, float target_speed);
void control_update(CarControl_t *ctrl);

void control_set_target(CarControl_t *ctrl, float target);

/* 发车入口：按键优先级最高，0x02 保持结束也走这里。
 * 调用即中止停车整动作并解除终点锁存，先开环死区输出100ms，再解锁所有指令。
 * 方向与 control_set_target 的符号一致：target>0 → 前进（开环 +MOTOR_CMD_DEADZONE） */
void control_start(CarControl_t *ctrl, float target);

/* 循迹偏差（归一化 ±100）与视觉接管标志
 * active=1 时外环航向基准每 60ms 对齐当前航向，避免与航向保持对冲 */
void control_set_track_error(CarControl_t *ctrl, float error);
void control_set_track_active(CarControl_t *ctrl, uint8 active);

/* 每拍姿态下发：当前航向(度)、陀螺角速度(度/s)、IMU 是否就绪
 * 航向误差由 control_update 按目标角计算，ISR 不再参与 */
void control_set_attitude(CarControl_t *ctrl, float yaw_now, float yaw_rate, uint8 imu_ready); 

/* 航向转向：设定目标航向(度)并接管方向环 / 退出回循迹 */
void control_yaw_steer(CarControl_t *ctrl, float target_deg);
void control_yaw_steer_off(CarControl_t *ctrl);

CarControl_t* control_get_state(void);

/* 0x02 普通停车（一次性完整动作）：
 *   反打 STOP_BRAKE_TICKS → 零输出 STOP_HOLD_TICKS → 按 resume_speed 自动恢复发车 → 动作结束。
 * 触发一次只跑一遍：动作期间（stop_state != IDLE）重复调用直接返回，不会再来一次反打。
 * 动作一结束就回到 IDLE，下一帧 0x02 正常生效（重发由上位机保证只发一次）。
 * 方向：target>0 时反打为反转、恢复发车为正转，与行车方向同一套符号。 */
void control_stop(CarControl_t *ctrl);

/* 终点：不保持、不自动恢复，按速度反打并锁存 finished（只能按键复位） */
void control_finish(CarControl_t *ctrl);

/* 发车状态：按键或 0x02 自动恢复置1，停车/终点清零。
 * 按键优先级最高，随时按下即可解锁所有指令 */
extern uint8 g_car_started;

/* 底层驱动 */
void motor_init(void);
void motor_pwm_set(float motor_l_pwm, float motor_r_pwm);
void servo_init(void);
void servo_pwm_set(uint16 pwm_us);
void encoder_init(void);
void encoder_read(EncoderState_t *enc);


#endif /* CONTRO_H */
