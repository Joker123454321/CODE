/**
  ******************************************************************************
  * @file    pursuit.c
  * @brief   纯追踪实现（延迟补偿 + 曲率前馈 + 曲率限速 + 角速度环）
  ******************************************************************************
  */
#include <math.h>

#include "board_config.h"
#include "pursuit.h"

static PursuitOut s_out;
static float      s_i_term;      /* 角速度环积分项（rad/s 口径） */

/* 运行时可调参数（无线 P 命令改），初值取 board_config.h 的默认值 */
static float s_pursuit_lat = LAT_ACC_MAX_CM_S2;
static float s_rate_kp = PURSUIT_RATE_KP;
static float s_rate_ki = PURSUIT_RATE_KI;

/* 小工具：不用 fmaxf/fminf，避免再给库/microlib 添麻烦 */
static float clampf(float x, float lo, float hi)
{
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

void Pursuit_Init(void)
{
    Pursuit_Reset();
    s_out.x_m = 0.0f;
    s_out.y_m = 0.0f;
    s_out.kappa = 0.0f;
    s_out.v_limit_cm_s = 0.0f;
    s_out.v_cm_s = 0.0f;
    s_out.omega_ff = 0.0f;
    s_out.omega = 0.0f;
    s_out.valid = 0u;
}

void Pursuit_Reset(void)
{
    s_i_term = 0.0f;
}

void Pursuit_SetTuning(float lat_acc_cm_s2, float rate_kp, float rate_ki)
{
    s_pursuit_lat = clampf(lat_acc_cm_s2, 50.0f, 2000.0f);
    s_rate_kp = clampf(rate_kp, 0.0f, 5.0f);
    s_rate_ki = clampf(rate_ki, 0.0f, 5.0f);
}

void Pursuit_GetTuning(float *lat_acc_cm_s2, float *rate_kp, float *rate_ki)
{
    if (lat_acc_cm_s2 != 0) {
        *lat_acc_cm_s2 = s_pursuit_lat;
    }
    if (rate_kp != 0) {
        *rate_kp = s_rate_kp;
    }
    if (rate_ki != 0) {
        *rate_ki = s_rate_ki;
    }
}

uint8_t Pursuit_Step(float x_m, float y_m, float age_s,
                     float v_now_cm_s, float yaw_rate_rad_s,
                     float v_nom_cm_s, float gain_scale,
                     PursuitOut *out)
{
    float dt;
    float travel_m;
    float theta;
    float c;
    float s;
    float xr;
    float x1;
    float y1;
    float lookahead_cm;
    float l2;
    float kappa;
    float v_lim;
    float v;
    float omega;
    float omega_max;
    float i_max;
    float err;

    if (out == 0) {
        out = &s_out;
    }

    /* ---------- 0) 名义车速不合法：本拍不出有效输出 ---------- */
    if (v_nom_cm_s <= 0.0f) {
        out->valid = 0u;
        out->omega = 0.0f;
        out->v_cm_s = 0.0f;
        return 0u;
    }

    /* ---------- 1) 延迟补偿 ----------
     * 帧描述的是 age 秒前的车体系；用车体在这段时间的平移与旋转，
     * 把这个点重新表达到"当前车体系"：
     *     xr = x - v·dt ,  θ = ω·dt
     *     x1 =  cosθ·xr + sinθ·y
     *     y1 = -sinθ·xr + cosθ·y
     * 车在此期间左转过 θ>0 时，原来正前方的点现在偏向右侧（y1<0）。 */
    dt = clampf(age_s, 0.0f, (float)PURSUIT_LATENCY_MAX_MS / 1000.0f);
    travel_m = (v_now_cm_s * dt) / 100.0f;
    theta = yaw_rate_rad_s * dt;
    c = cosf(theta);
    s = sinf(theta);
    xr = x_m - travel_m;
    x1 = c * xr + s * y_m;
    y1 = -s * xr + c * y_m;

    out->x_m = x1;
    out->y_m = y1;

    /* ---------- 2) 曲率 κ = 2·y/(x²+y²) ----------
     * x1 太小（车头贴线/噪声）时分母会爆，所以给前向距离一个下限；
     * 限的是分母里的 L，几何点本身不动。 */
    lookahead_cm = x1 * 100.0f;
    if (lookahead_cm < PURSUIT_LOOKAHEAD_MIN_CM) {
        lookahead_cm = PURSUIT_LOOKAHEAD_MIN_CM;
    }
    l2 = (lookahead_cm * lookahead_cm) / 10000.0f;   /* → m² */
    if (l2 < 1e-6f) {
        l2 = 1e-6f;
    }
    kappa = (2.0f * y1) / (l2 + y1 * y1);

    /* 曲率增益（环岛内收小舵量） */
    kappa *= clampf(gain_scale, 0.1f, 2.0f);
    kappa = clampf(kappa, -PURSUIT_KAPPA_MAX, PURSUIT_KAPPA_MAX);
    out->kappa = kappa;

    /* ---------- 3) 曲率限速：v = √(a_lat / κ_cm) ---------- */
    if (fabsf(kappa) > 1e-4f) {
        v_lim = sqrtf((s_pursuit_lat * 100.0f) / fabsf(kappa));
    } else {
        v_lim = SPEED_MAX_CM_S;
    }
    out->v_limit_cm_s = v_lim;

    v = (v_nom_cm_s < v_lim) ? v_nom_cm_s : v_lim;
    if (v > SPEED_MAX_CM_S) {
        v = SPEED_MAX_CM_S;
    }
    out->v_cm_s = v;

    /* ---------- 4) 前馈 ω_ff = (v/100)·κ ---------- */
    omega = (v / 100.0f) * kappa;
    out->omega_ff = omega;

    /* ---------- 5) 角速度环：修滑移/地面差异，阻尼靠陀螺 ---------- */
#if (PURSUIT_RATE_LOOP_ENABLE == 1)
    {
        float ctrl_dt = CONTROL_DT_S;

        err = omega - yaw_rate_rad_s;
        s_i_term += err * ctrl_dt * s_rate_ki;
        i_max = PURSUIT_RATE_I_MAX;
        s_i_term = clampf(s_i_term, -i_max, i_max);
        omega += (s_rate_kp * err) + s_i_term;
    }
#else
    (void)err;
    (void)i_max;
#endif

    /* ---------- 6) 角速度限幅：侧向加速度 + 绝对上限 ----------
     * a = v·ω ⇒ |ω| ≤ a_lat / v。低速时 v 很小，必须给分母下限，
     * 否则停车瞬间会把 ω 放大到几十 rad/s。 */
    {
        float v_m = v / 100.0f;
        if (v_m < 0.1f) {
            v_m = 0.1f;
        }
        omega_max = (s_pursuit_lat / 100.0f) / v_m;
        if (omega_max > OMEGA_MAX_RAD_S) {
            omega_max = OMEGA_MAX_RAD_S;
        }
        if (omega_max < 1.0f) {
            omega_max = 1.0f;
        }
        omega = clampf(omega, -omega_max, omega_max);
    }

    out->omega = omega;
    out->valid = 1u;
    return 1u;
}

const PursuitOut *Pursuit_GetLast(void)
{
    return &s_out;
}
