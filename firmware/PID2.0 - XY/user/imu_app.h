
#ifndef IMU_APP_H
#define IMU_APP_H

#include "zf_common_headfile.h"

/* 三维向量 / 欧拉角（原 app_types.h 内容，源文件已丢失，这里就地定义） */
typedef struct
{
    float x;
    float y;
    float z;
} imu_vec3_t;

typedef struct
{
    float yaw;      /* 偏航角  度 */
    float roll;     /* 横滚角  度 */
    float pitch;    /* 俯仰角  度 */
} imu_euler_t;

typedef struct
{
    float       acc_x, acc_y, acc_z;    /* 加速度 g */
    float       gyro_x, gyro_y, gyro_z; /* 角速度 度/s */
    imu_vec3_t  car_acc;                /* 去重力后车体加速度 */
    imu_vec3_t  car_gyro;               /* 车体角速度 */
    imu_euler_t euler;                  /* 姿态角 */
    bool        ready;
    bool        attitude_initialising;
} imu_sample_t;

bool imu_app_init(imu_sample_t *sample);
void imu_app_sample(imu_sample_t *sample);
void imu_app_update_attitude(imu_sample_t *sample);

/* 获取当前 IMU 数据指针（供 VOFA 遥测等只读访问） */
imu_sample_t* imu_get_state(void);

#endif
