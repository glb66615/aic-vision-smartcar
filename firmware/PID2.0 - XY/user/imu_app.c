
#include "imu_app.h"
#include "param.h"
#include "zf_device_imu660rc.h"
#include <math.h>

#define IMU_STATUS_LED      (P19_0)
#define IMU_INIT_RETRY      (10)
#define IMU_CALIB_SAMPLES   (1000)                      /* 上电静止采样次数，计算 gyro 零偏（10ms 周期下约 10s） */
#define IMU_CALIB_VERIFY    (250)                       /* 校准后验证采样次数（约 2.5s） */
#define IMU_CALIB_PASS      (0.05f)                     /* 验证通过阈值：|gyro-bias| 均值 < 此值 (度/s) */
#define IMU_CALIB_RETRY     (3)                         /* 校准重试次数 */
#define IMU_DT              (0.010f)                     /* 采样周期 10ms，与 CONTROL_PERIOD_MS 一致 */
#define IMU_COMP_ALPHA      (0.98f)                      /* 互补滤波系数，gyro 权重 */
#define IMU_STATIC_THRESH   (1.0f)                       /* 静止判定阈值 (度/s)，低于此值认为静止 */
#define IMU_BIAS_LR         (0.01f)                      /* 动态零偏学习率，静止时缓慢修正零偏 */

/* 全局单例指针，供 VOFA 等只读访问 */
static imu_sample_t *s_imu_ptr = NULL;
imu_sample_t* imu_get_state(void) { return s_imu_ptr; }

/* gyro 零偏（静止时的平均值） */
static float s_gyro_bias_x = 0.0f;
static float s_gyro_bias_y = 0.0f;
static float s_gyro_bias_z = 0.0f;

bool imu_app_init(imu_sample_t *sample)
{
    uint8 retry_count = 0;
    uint32 i;
    float sx, sy, sz;

    if(NULL == sample)
    {
        return false;
    }

    s_imu_ptr = sample;

    gpio_init(IMU_STATUS_LED, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    sample->ready = false;
    sample->attitude_initialising = true;
    sample->car_acc.x = 0.0f;
    sample->car_acc.y = 0.0f;
    sample->car_acc.z = 0.0f;
    sample->car_gyro.x = 0.0f;
    sample->car_gyro.y = 0.0f;
    sample->car_gyro.z = 0.0f;
    sample->euler.yaw = 0.0f;
    sample->euler.roll = 0.0f;
    sample->euler.pitch = 0.0f;

    for(retry_count = 0; retry_count < IMU_INIT_RETRY; retry_count ++)
    {
        /* 禁用芯片内置四元数，直接读 acc/gyro 原始数据，自己做姿态解算 */
        if(!imu660rc_init(IMU660RC_QUARTERNION_DISABLE))
        {
            sample->ready = true;
            break;
        }

        gpio_toggle_level(IMU_STATUS_LED);
        system_delay_ms(100);
    }

    if(!sample->ready)
    {
        gpio_set_level(IMU_STATUS_LED, GPIO_HIGH);
        return false;
    }

    /* ---- gyro 零偏校准：采样→取平均→验证，验证不通过则重试 ---- */
    for(retry_count = 0; retry_count < IMU_CALIB_RETRY; retry_count ++)
    {
        uint32 j;
        float err_x, err_y, err_z;

        /* 采样取平均 */
        sx = sy = sz = 0.0f;
        for(i = 0; i < IMU_CALIB_SAMPLES; i++)
        {
            imu660rc_get_gyro();
            sx += imu660rc_gyro_transition(imu660rc_gyro_x);
            sy += imu660rc_gyro_transition(imu660rc_gyro_y);
            sz += imu660rc_gyro_transition(imu660rc_gyro_z);
            system_delay_ms(2);
        }
        s_gyro_bias_x = sx / (float)IMU_CALIB_SAMPLES;
        s_gyro_bias_y = sy / (float)IMU_CALIB_SAMPLES;
        s_gyro_bias_z = sz / (float)IMU_CALIB_SAMPLES;

        /* 验证：再采样，检查减零偏后是否足够接近 0 */
        err_x = err_y = err_z = 0.0f;
        for(j = 0; j < IMU_CALIB_VERIFY; j++)
        {
            imu660rc_get_gyro();
            err_x += fabsf(imu660rc_gyro_transition(imu660rc_gyro_x) - s_gyro_bias_x);
            err_y += fabsf(imu660rc_gyro_transition(imu660rc_gyro_y) - s_gyro_bias_y);
            err_z += fabsf(imu660rc_gyro_transition(imu660rc_gyro_z) - s_gyro_bias_z);
            system_delay_ms(2);
        }
        err_x /= (float)IMU_CALIB_VERIFY;
        err_y /= (float)IMU_CALIB_VERIFY;
        err_z /= (float)IMU_CALIB_VERIFY;

        /* 三轴残差都小于阈值，校准通过 */
        if(err_x < IMU_CALIB_PASS && err_y < IMU_CALIB_PASS && err_z < IMU_CALIB_PASS)
        {
            break;
        }
        gpio_toggle_level(IMU_STATUS_LED);  /* 校准中 LED 闪烁 */
    }

    sample->attitude_initialising = false;
    gpio_set_level(IMU_STATUS_LED, GPIO_LOW);
    return true;
}

void imu_app_sample(imu_sample_t *sample)
{
    float acc_x, acc_y, acc_z;
    float gyro_x, gyro_y, gyro_z;
    float acc_roll, acc_pitch;

    if((NULL == sample) || (!sample->ready))
    {
        return;
    }

    /* 读取原始加速度和角速度 */
    imu660rc_get_acc();
    imu660rc_get_gyro();

    /* 转换为实际单位并减去零偏 */
    acc_x  = imu660rc_acc_transition(imu660rc_acc_x);
    acc_y  = imu660rc_acc_transition(imu660rc_acc_y);
    acc_z  = imu660rc_acc_transition(imu660rc_acc_z);
    gyro_x = imu660rc_gyro_transition(imu660rc_gyro_x) - s_gyro_bias_x;
    gyro_y = imu660rc_gyro_transition(imu660rc_gyro_y) - s_gyro_bias_y;
    gyro_z = imu660rc_gyro_transition(imu660rc_gyro_z) - s_gyro_bias_z;

    sample->acc_x  = acc_x;
    sample->acc_y  = acc_y;
    sample->acc_z  = acc_z;
    sample->gyro_x = gyro_x;
    sample->gyro_y = gyro_y;
    sample->gyro_z = gyro_z;

    /* 车体角速度直通 */
    sample->car_gyro.x = gyro_x;
    sample->car_gyro.y = gyro_y;
    sample->car_gyro.z = gyro_z;

    /* 去重力后的车体加速度（简化：仅去掉 Z 轴 1g） */
    sample->car_acc.x = acc_x;
    sample->car_acc.y = acc_y;
    sample->car_acc.z = acc_z - 1.0f;

    /* ---- 动态零偏跟踪：三轴角速度都接近 0 时认为静止，缓慢修正零偏 ---- */
    if(fabsf(gyro_x) < IMU_STATIC_THRESH &&
       fabsf(gyro_y) < IMU_STATIC_THRESH &&
       fabsf(gyro_z) < IMU_STATIC_THRESH)
    {
        s_gyro_bias_x += IMU_BIAS_LR * (imu660rc_gyro_transition(imu660rc_gyro_x) - s_gyro_bias_x);
        s_gyro_bias_y += IMU_BIAS_LR * (imu660rc_gyro_transition(imu660rc_gyro_y) - s_gyro_bias_y);
        s_gyro_bias_z += IMU_BIAS_LR * (imu660rc_gyro_transition(imu660rc_gyro_z) - s_gyro_bias_z);

        /* 静止时 yaw 不积分，避免零偏残留导致漂移 */
        gyro_z = 0.0f;
    }

    /* ---- 互补滤波姿态解算 ---- */
    /* 用加速度计计算 roll/pitch 参考角 */
    acc_roll  = atan2f(acc_y, acc_z) * 57.29578f;
    acc_pitch = atan2f(-acc_x, sqrtf(acc_y * acc_y + acc_z * acc_z)) * 57.29578f;

    /* roll/pitch：gyro 积分 + acc 修正 */
    sample->euler.roll  = IMU_COMP_ALPHA * (sample->euler.roll  + gyro_x * IMU_DT)
                        + (1.0f - IMU_COMP_ALPHA) * acc_roll;
    sample->euler.pitch = IMU_COMP_ALPHA * (sample->euler.pitch + gyro_y * IMU_DT)
                        + (1.0f - IMU_COMP_ALPHA) * acc_pitch;

    /* yaw：只能靠 gyro_z 积分（加速度计无法测航向） */
    sample->euler.yaw += gyro_z * IMU_DT;

    /* yaw 归一到 [-180, 180) */
    if(sample->euler.yaw > 180.0f)  sample->euler.yaw -= 360.0f;
    if(sample->euler.yaw < -180.0f) sample->euler.yaw += 360.0f;

    gpio_toggle_level(IMU_STATUS_LED);
}

void imu_app_update_attitude(imu_sample_t *sample)
{
    /* 姿态解算已在 imu_app_sample 内完成，此函数保留为空以兼容调用接口 */
    (void)sample;
}
