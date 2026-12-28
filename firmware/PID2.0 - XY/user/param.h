#ifndef PARAM_H
#define PARAM_H

/* ============================================================
 * 引脚占位 —— 用户填入实际引脚
 * 所有引脚用逐飞宏名 (Pxx_x / UARTx_TX_Pxx_x / NONE) 占位
 * ============================================================ */

/* ---- 左电机 ---- */
#define MOTOR_L_PWM_CH          TCPWM_CH09_P05_0   /* P05_0 左电机 PWM（硬件 PWM） */
#define MOTOR_L_DIR_PIN         P05_1              /* P05_1 左电机方向（GPIO） */

/* ---- 右电机 ---- */
#define MOTOR_R_PWM_CH          TCPWM_CH24_P09_0   /* P09_0 右电机 PWM（硬件 PWM） */
#define MOTOR_R_DIR_PIN         P09_1              /* P09_1 右电机方向（GPIO） */

/* ---- 左编码器 H2 (P19) ---- */
#define ENCODER_L_INDEX         TC_CH27_ENCODER
#define ENCODER_L_CH1           TC_CH27_ENCODER_CH1_P19_2
#define ENCODER_L_CH2           TC_CH27_ENCODER_CH2_P19_3

/* ---- 右编码器 H3 (P07) ---- */
#define ENCODER_R_INDEX         TC_CH07_ENCODER
#define ENCODER_R_CH1           TC_CH07_ENCODER_CH1_P07_6
#define ENCODER_R_CH2           TC_CH07_ENCODER_CH2_P07_7

/* ---- 舵机 ----
 * 原理图网络名 "0.3" = P00_3 → TCPWM0 CH13
 * 换通道要同步改 contro.c 的 servo_tc */
#define SERVO_PWM_CH            TCPWM_CH13_P00_3

/* ---- 无线串口（VOFA+ 上位机） ----
 * P04_1 = UART1_TX,  P04_0 = UART1_RX
 * 逐飞库固定引脚映射，直接用 UART1 即可 */
#define WIRELESS_UART           UART_1
#define WIRELESS_UART_BAUD      115200
#define WIRELESS_UART_TX        UART1_TX_P04_1
#define WIRELESS_UART_RX        UART1_RX_P04_0

/* ---- 香橙派有线串口（H5 座子: P14_1=TX, P14_0=RX, 33R 串阻） ----
 * 与无线串口共用同一套二进制协议/文本命令，应答仍由无线串口返回 */
#define LINK_UART               UART_4
#define LINK_UART_BAUD          115200
#define LINK_UART_TX            UART4_TX_P14_1
#define LINK_UART_RX            UART4_RX_P14_0


/* ============================================================
 * 归一化参考 —— 控制链路全部使用 [-100, +100]
 * ============================================================ */

/* 编码器归一化参考值：全速运转一个控制周期产生的脉冲数
 * 周期 5→10ms 后同车速单周期脉冲翻倍，已由 400 理论换算为 800，
 * 建议重新实测校准：电机开环全速运转 1 秒读数，除以 (1000 / CONTROL_PERIOD_MS) 即得 */
#define ENCODER_MAX_SPEED       800.0f

/* 电机控制命令范围（归一化）
 * 实测 m15 才起步 → 死区 15；用户要求最高不超过 50% */
#define MOTOR_CMD_MAX           50.0f
#define MOTOR_CMD_DEADZONE      15.0f   /* 按键发车的开环死区占空比 */

/* 电机硬件 PWM 满量程（逐飞库 PWM_DUTY_MAX = 10000） */
#define MOTOR_PWM_MAX           10000.0f

/* 电机 PWM 频率 (Hz)，10000 = 10kHz 人耳听不到 */
#define MOTOR_PWM_FREQ          10000


/* ============================================================
 * 舵机 PWM（硬件层）
 * ============================================================ */

#define SERVO_CENTER_US         1360    /* 中位脉宽，上电即输出此值（换舵机后实测校正） */
#define SERVO_LEFT_US           1660    /* 中位 +300，与右侧对称 */
#define SERVO_RIGHT_US          1060    /* 中位 -300，与左侧对称 */

/* 舵机归一化命令范围 —— 舵机独立用 ±100，不受电机 50 限幅影响 */
#define SERVO_CMD_MIN           (-100)
#define SERVO_CMD_MAX           (+100)


/* ============================================================
 * PID 参数（全部归一化：Kp/Ki/Kd ∈ [0, 1]）
 * 误差和输出都在 [-100, +100]，K=0.5 就是"误差打一半到输出"
 * ============================================================ */

/* 速度环 —— 左右轮共用 PI，前馈左右独立
 * 输出限幅 ±50（MOTOR_CMD_MAX）
 * 已整定（架空实测）：Kp 0.379 / Ki 0.012 / kfL 0.75 / kfR 0.78 */
#define SPD_KP      0.379f
#define SPD_KI      0.012f
#define SPD_KD      0.00f
#define SPD_OUT_LIM MOTOR_CMD_MAX     /* ±50 */
#define SPD_I_LIM   25.0f             /* 积分限幅，约 0.5 * OUT_LIM */
#define SPD_KFF_L   0.75f             /* 左轮前馈 [0,1]，线上用 sfl 调 */
#define SPD_KFF_R   0.78f             /* 右轮前馈 [0,1]，线上用 sfr 调 */

/* 方向环 */
#define DIR_KP      0.63f             /* 内环 P：航向误差(±30°归一化) → 舵机 */
#define DIR_KI      0.00f             /* 方向环 Ki 一般保持 0 */
#define DIR_KD      0.10f
#define DIR_OUT_LIM 100.0f
#define DIR_I_LIM   50.0f


/* ============================================================
 * 双电机批次差异补偿（乘法系数，1.0 = 不补偿）
 * 实测直行跑偏时微调：左轮慢点调小 MOTOR_L_SCALE
 * ============================================================ */
#define MOTOR_L_SCALE           1.0f
#define MOTOR_R_SCALE           1.0f


/* ============================================================
 * 目标速度（归一化 0~50，30 = 中低速，限幅内）
 * 上电默认 0 = 静止，需要运行时 VOFA 发 v30 启动
 * ============================================================ */
#define TARGET_SPEED            0.0f

/* 启动按键：P20_3 上拉输入，按下接地为低电平，触发后以固定速度运行
 * 消抖在 PIT_CH1（10ms）内做时间窗：连续 N 拍低电平才判按下 */
#define KEY_START_PIN           (P20_3)
#define KEY_START_SPEED         7.00f
#define KEY_DEBOUNCE_TICKS      3       /* 3 × 10ms = 30ms 时间窗 */


/* ============================================================
 * 差速补偿（可选）
 * 舵机打角越大，内轮目标速度越低。0.0 = 关闭
 * ============================================================ */
#define DIFF_COMP_FACTOR        0.15f


/* ============================================================
 * 控制调度
 * ============================================================ */

#define CONTROL_PERIOD_MS       10      /* 控制周期 ms */
#define SLOW_TASK_PERIOD_MS     10      /* 慢速任务周期 ms（串口/屏幕，PIT_CH1） */


/* ============================================================
 * 循迹偏差
 * ============================================================ */

/* 方向极性：0=正常，1=翻转
 * 实测舵机方向与偏差反了改这个 */
#define TRACK_ERROR_INVERT      0

/* 0x02 普通停车是一个"完整动作"，触发一次只跑一遍：
 *   反打 → 立即清输出保持 → 自动恢复发车 → 动作结束（回 IDLE）
 * 动作期间重复收到 0x02 一律忽略；动作一结束，下一帧 0x02 立即生效。
 * （重发由上位机保证只发一次，固件不再做恢复后的静默期）
 * 方向与行车方向同一套符号：target=+7 → 反打为负（反转），恢复时仍为 +7 前进。
 * 按键发车与自动恢复的最初100ms固定使用死区占空比，不经过速度环 */
#define STOP_BRAKE_DUTY         12.0f   /* 反打力度；小于 MOTOR_CMD_DEADZONE 时低速刹不动 */
#define STOP_BRAKE_TICKS        10      /* 10 × 10ms = 100ms，普通停车固定反打 */
#define STOP_HOLD_TICKS         40      /* 40 × 10ms = 400ms，反打后的零输出保持 */
#define STARTUP_OPEN_LOOP_TICKS 10      /* 10 × 10ms = 100ms，按键发车开环启动 */
#define STOP_BRAKE_MAX_TICKS    60      /* 60 × 10ms = 600ms，终点用：刹到停稳为止的上限 */
#define STOP_SPEED_EPS          1.5f    /* 终点判停稳门限；普通停车的100ms反打不看速度 */

/* 航向转向(yaw steer)：航向偏差(度) → 方向环输入 ±100 的满量程
 * 30 = 偏 30° 方向打满（实际 PWM 被 ±300us 限幅，约 18° 后进入饱和）
 * 估算初值，偏小会转向迟钝，偏大会画龙
 * 极性反了改 YAW_INVERT（与 TRACK_ERROR_INVERT 独立） */
#define YAW_FULL_SCALE_DEG      30.0f
#define YAW_INVERT              1
#define YAW_DEADBAND_DEG        0.8f    /* 内环航向死区(度)：|角误差| < 此值不打舵，输出回中 */

/* ============================================================
 * 串级方向控制：外环(视觉位置, 60ms) → 内环(航向, 10ms)
 * 外环输出"目标航向偏置(度)"，内环追角并输出舵机。
 * 死区只放外环（归一化偏差）；内环不加死区，否则外环积分永远追不上。
 * ============================================================ */
#define YAW_CASCADE_ENABLE      1       /* 0=退回单环（视觉偏差直连舵机） */
#define OUTER_PERIOD_DIV        6       /* 外环分频：6 × 10ms = 60ms，输入为 30ms 偏差帧的最新有效值 */
#define POS_KP                  0.31f   /* 外环 P：偏差(±100) → 目标航向(度)，0.31 = 偏差37给 11.5° */
#define POS_KI                  0.00f   /* 外环 I：视觉有静差再开，先留 0 */
#define POS_KD                  0.00f   /* 外环 D（前瞻前馈）：视觉噪声大，先留 0 */
#define POS_OUT_LIM             30.0f   /* 目标航向偏置限幅(度)，与 YAW_FULL_SCALE_DEG 对齐 */
#define POS_I_LIM               10.0f
#define TRACK_DEADBAND          1.0f    /* 外环死区（归一化偏差），带内视为 0 */
/* 外环极性：上位机约定"画面右侧偏差为正"，车需向右修正
 * 0 = 正偏差 → 目标航向为正 → 内环输出负 → 舵机右打
 * 1 = 正偏差 → 目标航向为负 → 内环输出正 → 舵机左打
 * 前提：YAW_INVERT 已按实车验证正确；串级后车往反方向打就翻这个，
 * 不要去翻 YAW_INVERT */
#define POS_INVERT              0

/* 内环 D 项：直接用陀螺角速度，代替航向误差差分
 * D = -YAW_RATE_KD × 角速度(归一化/秒)；0.004 ≈ 角速度 60°/s 给 8 的阻尼量 */
#define YAW_RATE_KD             0.004f

/* 定角转弯（上位机 0x04/0x05、文本 y）：到位判定 + 超时保护 */
#define YAW_TURN_DONE_DEG       2.0f    /* 航向误差小于此值视为到位 */
#define YAW_TURN_DONE_CNT       5       /* 连续到位拍数 (×10ms) */
#define YAW_TURN_TIMEOUT_TICKS  300     /* 3s 未到位强制退出，防止卡死 */

/* 航向基准：视觉接管时直接对齐当前航向（见 contro.c），
 * 无视觉时冻结，退回上电航向保持 */

/* 总安全开关：0=禁用控制，1=正常运行
 * 输出已被限幅 ±50，调试时先架空车轮 */
#define CONTROL_ENABLE          1

#endif /* PARAM_H */
