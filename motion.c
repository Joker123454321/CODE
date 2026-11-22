/**
  ******************************************************************************
  * @file    motion.c
  * @brief   运动原语实现：唯一的 (v, ω) 出口
  ******************************************************************************
  */
#include "board_config.h"
#include "line_follow.h"
#include "motion.h"
#include "pursuit.h"

static MotionKind s_current = MOTION_STOP;

void Motion_Init(void)
{
    Pursuit_Init();
    LineFeed_Init();
    s_current = MOTION_STOP;
}

void Motion_Reset(void)
{
    Pursuit_Reset();
    LineFeed_Reset();
}

MotionKind Motion_Current(void)
{
    return s_current;
}

const char *Motion_Name(MotionKind kind)
{
    switch (kind) {
    case MOTION_PATH:
        return "PATH";
    case MOTION_YAW_HOLD:
        return "YAW";
    case MOTION_STOP:
    default:
        return "STOP";
    }
}

uint8_t Motion_FollowPath(const MotionPathIn *in, float dt, float *v_out, float *w_out)
{
    float v;
    float w;

    s_current = MOTION_PATH;

    v = 0.0f;
    w = 0.0f;

#if (PURSUIT_ENABLE == 1)
    {
        PursuitOut out;

        (void)dt;
        if (Pursuit_Step(in->x_m, in->y_m, in->age_s,
                         in->v_now_cm_s, in->yaw_rate,
                         in->v_nom_cm_s, in->gain_scale, &out) != 0u) {
            v = out.v_cm_s;
            w = out.omega;
        }
    }
    (void)in->dev;
#else
    {
        /* 保险开关：退回"归一化偏差 → PID → ω"，速度沿用旧的按偏差降速 */
        float v_curve;
        float a;

        v_curve = in->v_nom_cm_s * (V_CURVE_CM_S / V_LINE_CM_S);
        a = BOARD_ABS(in->dev);
        if (a >= LINE_CURVE_DEV) {
            v = v_curve;
        } else if (a >= (LINE_CURVE_DEV * 0.5f)) {
            v = (in->v_nom_cm_s + v_curve) * 0.5f;
        } else {
            v = in->v_nom_cm_s;
        }
        w = LineFeed_UpdateScaled(in->dev, v, dt, in->gain_scale);
    }
#endif

    if (v_out != 0) {
        *v_out = v;
    }
    if (w_out != 0) {
        *w_out = w;
    }
    return (v > 0.0f) ? 1u : 0u;
}

void Motion_YawHold(float dt, float v_nom_cm_s, float yaw_err_rad,
                    float yaw_rate, float *v_out, float *w_out)
{
    s_current = MOTION_YAW_HOLD;

    if (v_out != 0) {
        *v_out = v_nom_cm_s;
    }
    if (w_out != 0) {
        *w_out = LineFeed_YawHold(yaw_err_rad, yaw_rate, dt);
    }
}

void Motion_Stop(float *v_out, float *w_out)
{
    s_current = MOTION_STOP;

    Pursuit_Reset();
    LineFeed_Reset();

    if (v_out != 0) {
        *v_out = 0.0f;
    }
    if (w_out != 0) {
        *w_out = 0.0f;
    }
}
