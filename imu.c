/**
  ******************************************************************************
  * @file    imu.c
  * @brief   MPU6050 航向估计实现
  *
  *          注意：I2C 读一次 14 字节是**阻塞**的（HAL 100 ms 超时），
  *          所以只在主循环里读，绝不放进 TIM6 中断。
  *
  *          一次读 14 字节已经把三轴**加速度**一起取回来了（`mpu6050_acc_x/y/z`），
  *          本文件用它在标定时测重力方向（安装/水平自检）。**不拿它修正 yaw** ——
  *          原因见 imu.h 里的说明：加速度计测不到绕竖直轴的转动，弯里还会把
  *          0.33 g 的侧向加速度误判成 18° 倾斜。
  ******************************************************************************
  */
#include <math.h>

#include "NEUQ_lib_include.h"

#include "board_config.h"
#include "encoder.h"
#include "imu.h"

static uint8_t  s_ready      = 0;
static uint8_t  s_calib_req  = 0;
static float    s_bias_dps   = 0.0f;   /* 陀螺零偏（°/s） */
static float    s_rate_dps   = 0.0f;
static float    s_rate_rad_s = 0.0f;
static float    s_yaw_rad    = 0.0f;
static uint32_t s_last_ms    = 0;

/* 上电静止时测到的重力方向（传感器轴向，单位 g）与倾角 */
static float    s_grav_g[3]  = { 0.0f, 0.0f, 1.0f };
static float    s_tilt_deg   = 0.0f;

/* --------------------------------------------------------------------------
 * 静止零偏标定 + 重力方向自检
 *
 * 为什么顺便测重力：这是唯一"零成本"能发现的安装类错误 ——
 * IMU 装歪、车没放平、垫了东西，都会让所有角度静默偏移，而平时看不出来。
 * ------------------------------------------------------------------------ */
static void imu_calibrate(void)
{
    float    sum_g;
    float    sum_ax;
    float    sum_ay;
    float    sum_az;
    float    n;
    float    mag;
    uint32_t i;

    sum_g  = 0.0f;
    sum_ax = 0.0f;
    sum_ay = 0.0f;
    sum_az = 0.0f;

    for (i = 0; i < IMU_CALIB_SAMPLES; i++) {
        NEUQ_MPU6050_read_data();
        sum_g  += MPU6050_gyro_transition(mpu6050_gyro_z);
        sum_ax += MPU6050_acc_transition(mpu6050_acc_x);
        sum_ay += MPU6050_acc_transition(mpu6050_acc_y);
        sum_az += MPU6050_acc_transition(mpu6050_acc_z);
        NEUQ_Delay_ms(2);
    }

    n = (float)IMU_CALIB_SAMPLES;
    s_bias_dps = sum_g / n;

    s_grav_g[0] = sum_ax / n;
    s_grav_g[1] = sum_ay / n;
    s_grav_g[2] = sum_az / n;

    /* 倾角：重力与传感器 Z 轴的夹角。装平了 Z 轴朝上、重力在 -Z 方向，
     * 所以用 |az|/|g| 算夹角；传感器 Z 不一定朝上，取绝对值即可说明"偏离竖直多少度"。 */
    mag = sqrtf((s_grav_g[0] * s_grav_g[0]) +
                (s_grav_g[1] * s_grav_g[1]) +
                (s_grav_g[2] * s_grav_g[2]));
    if (mag > 0.2f) {
        float c;

        c = BOARD_ABS(s_grav_g[2]) / mag;
        if (c > 1.0f) {
            c = 1.0f;
        }
        s_tilt_deg = acosf(c) * BOARD_RAD2DEG;
    } else {
        /* |g| 明显不是 1g：没读到数据 / 量程配错 / 传感器坏 */
        s_tilt_deg = 90.0f;
    }

    s_yaw_rad = 0.0f;
    s_last_ms = HAL_GetTick();
}

void IMU_Init(void)
{
    s_ready = 0;
    s_yaw_rad = 0.0f;
    s_rate_dps = 0.0f;
    s_rate_rad_s = 0.0f;
    s_tilt_deg = 0.0f;

    if (NEUQ_MPU6050_init() == 0u) {
        /* 没接陀螺也能跑：race.c 会改用轮速差估计航向 */
        s_ready = 0;
        return;
    }
    s_ready = 1;
    imu_calibrate();
}

void IMU_RequestBiasCalib(void)
{
    s_calib_req = 1;
}

void IMU_Poll(void)
{
    uint32_t now;
    uint32_t dt_ms;
    float    raw_dps;
    float    dt_s;

    if (!s_ready) {
        return;
    }

    now = HAL_GetTick();

    if (s_calib_req) {
        s_calib_req = 0;
        imu_calibrate();
        return;
    }

    if ((now - s_last_ms) < 5u) {
        return;                 /* 限到 200 Hz，省 I2C 带宽 */
    }
    dt_ms = now - s_last_ms;
    s_last_ms = now;
    dt_s = (float)dt_ms * 0.001f;

    NEUQ_MPU6050_read_data();
    raw_dps = MPU6050_gyro_transition(mpu6050_gyro_z) * IMU_RATE_SIGN;

    /* 停车静止时缓慢跟踪零偏，抑制温漂；有速度时绝不动零偏 */
    if ((BOARD_ABS(raw_dps - s_bias_dps) < 1.2f) &&
        (BOARD_ABS(Encoder_GetSpeedL()) < 2.0f) &&
        (BOARD_ABS(Encoder_GetSpeedR()) < 2.0f)) {
        s_bias_dps += 0.002f * (raw_dps - s_bias_dps);
    }

    s_rate_dps   = raw_dps - s_bias_dps;
    s_rate_rad_s = s_rate_dps * BOARD_DEG2RAD;
    s_yaw_rad   += s_rate_rad_s * dt_s;

    /* 归一化到 ±π */
    while (s_yaw_rad > BOARD_PI_F) {
        s_yaw_rad -= BOARD_TWO_PI_F;
    }
    while (s_yaw_rad < -BOARD_PI_F) {
        s_yaw_rad += BOARD_TWO_PI_F;
    }
}

uint8_t IMU_IsReady(void)
{
    return s_ready;
}

float IMU_GetYawRad(void)
{
    return s_yaw_rad;
}

float IMU_GetYawRate(void)
{
    return s_rate_rad_s;
}

void IMU_SetYawRad(float rad)
{
    s_yaw_rad = rad;
}

void IMU_GetAccelG(float *x, float *y, float *z)
{
    if (x != 0) {
        *x = MPU6050_acc_transition(mpu6050_acc_x);
    }
    if (y != 0) {
        *y = MPU6050_acc_transition(mpu6050_acc_y);
    }
    if (z != 0) {
        *z = MPU6050_acc_transition(mpu6050_acc_z);
    }
}

void IMU_GetGravityG(float *x, float *y, float *z)
{
    if (x != 0) {
        *x = s_grav_g[0];
    }
    if (y != 0) {
        *y = s_grav_g[1];
    }
    if (z != 0) {
        *z = s_grav_g[2];
    }
}

float IMU_GetTiltDeg(void)
{
    return s_tilt_deg;
}
