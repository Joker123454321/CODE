/**
  ******************************************************************************
  * @file    race.c
  * @brief   决策层实现：Mode × Element × Motion
  *
  *          三层结构：
  *
  *          Mode    = 运行阶段（发车/跑/停/完成）。管仲裁与安全：
  *                    急停键、报警、视觉来源、停车停稳、第二圈。
  *          Element = 几何元素（LINE/CROSS/RING/GAP），**表驱动**：
  *                    每个元素只写"正常情况怎么走"，超时/最大里程由本层统一兜底。
  *          Motion  = 运动原语（由 motion.c 提供），元素只选原语不算 PWM。
  *
  *          三个"安全兜底"仍然贯穿全文：
  *            1) 丢线：沿用最后一帧预瞄点 → 保航向 → 停车报警；
  *            2) 元素：进入有条件（标志持续 + 元素间隔），退出有里程/转角判据，
  *               并且超时/超里程都由 k_elem_ops[] 统一处理；
  *            3) 停车：目标归零后还要实测轮速降下来才算停稳。
  *
  *          判据、阈值、优先级由 tests/host/test_race.c 覆盖。
  ******************************************************************************
  */
#include "NEUQ_lib_include.h"

#include "board_config.h"
#include "alarm.h"
#include "board_io.h"
#include "chassis.h"
#include "comm.h"
#include "encoder.h"
#include "imu.h"
#include "motion.h"
#include "race.h"
#include "wheel_speed.h"

/* ==========================================================================
 * 元素内部子状态与元素表
 * ======================================================================== */
typedef enum
{
    RING_PHASE_ENTER = 0,
    RING_PHASE_FOLLOW,
    RING_PHASE_EXIT
} RingPhase;

typedef enum
{
    ELEM_STAY = 0,
    ELEM_DONE          /* 正常退出，回 LINE */
} ElemResult;

typedef struct
{
    RaceElement id;
    const char *name;
    uint8_t  (*want)(void);                          /* LINE 里判是否进入 */
    void     (*on_enter)(void);
    ElemResult (*run)(float dt, float *v, float *w); /* 正常单拍逻辑 */
    uint32_t timeout_ms;                             /* 0 = 不限 */
    float    max_cm;                                 /* 0 = 不限 */
    void     (*on_fail)(void);                       /* 超时/超里程兜底 */
} ElemOps;

/* ==========================================================================
 * 状态
 * ======================================================================== */
static RaceMode    s_mode = RACE_MODE_INIT;
static RaceElement s_elem = RACE_ELEMENT_LINE;
static uint32_t    s_mode_ms = 0;
static uint32_t    s_elem_ms = 0;
static uint32_t    s_state_ms = 0;      /* 最近一次模式或元素切换的时刻 */
static uint32_t    s_race_start_ms = 0;
static uint8_t     s_lap = 0;

static float       s_cmd_v = 0.0f;
static float       s_cmd_w = 0.0f;

/* --- 元素公共上下文 --- */
static float       s_elem_odom = 0.0f;
static float       s_elem_yaw = 0.0f;
static float       s_last_elem_odom = 0.0f;

/* --- 环岛 --- */
static RingPhase   s_ring_phase = RING_PHASE_ENTER;
static uint32_t    s_ring_phase_ms = 0;
static float       s_ring_sign = 1.0f;
static float       s_ring_progress = 0.0f;
static float       s_ring_exit_odom = 0.0f;
static float       s_prev_heading = 0.0f;

/* --- 标志确认定时器 --- */
static uint32_t    s_t_cross = 0;
static uint32_t    s_t_ring = 0;
static uint32_t    s_t_gap = 0;
static uint32_t    s_t_relock = 0;

/* --- 丢线处理 --- */
static float       s_hold_x = 0.0f;      /* 最后一帧预瞄点（米） */
static float       s_hold_y = 0.0f;
static float       s_hold_age_s = 0.0f;  /* 收帧那一刻它自带的年龄（相机+链路延迟） */
static uint8_t     s_hold_valid = 0;
static float       s_hold_dev = 0.0f;    /* 只用于环岛进环方向与 PURSUIT_ENABLE=0 */
static uint32_t    s_vision_ok_ms = 0;
static float       s_hold_yaw = 0.0f;
static uint8_t     s_hold_yaw_valid = 0;

/* --- 航向（无陀螺时的轮速差估计） --- */
static float       s_odom_yaw = 0.0f;

/* --- 停车 --- */
static uint32_t    s_stop_stable_ms = 0;
static uint32_t    s_lap1_ms = 0;
static uint8_t     s_stop_req = 0;

/* --- 可在线调整的参数 --- */
static float       s_v_base = V_LINE_CM_S;

/* --- 手动调试目标 --- */
static float       s_manual_l = 0.0f;
static float       s_manual_r = 0.0f;

/* ==========================================================================
 * 小工具
 * ======================================================================== */
static float wrap_pi(float a)
{
    while (a > BOARD_PI_F) {
        a -= BOARD_TWO_PI_F;
    }
    while (a < -BOARD_PI_F) {
        a += BOARD_TWO_PI_F;
    }
    return a;
}

static void beep(uint16_t ms)
{
    BoardIO_Buzzer(ms);
}

/* 当前航向：有陀螺用陀螺，没有就用轮速差 */
static float heading(void)
{
    if (IMU_IsReady()) {
        return IMU_GetYawRad();
    }
    return s_odom_yaw;
}

static float yaw_rate(void)
{
    if (IMU_IsReady()) {
        return IMU_GetYawRate();
    }
    return (Encoder_GetSpeedR() - Encoder_GetSpeedL()) / TRACK_WIDTH_CM;
}

static uint32_t vision_flags(void)
{
    return (uint32_t)Comm_GetVision()->flags;
}

static uint8_t vision_ok(void)
{
    if (!Comm_VisionIsFresh(HAL_GetTick())) {
        return 0;
    }
    return ((vision_flags() & VISION_FLAG_VALID) != 0u) ? 1u : 0u;
}

static void clear_flag_timers(void)
{
    s_t_cross  = 0;
    s_t_ring   = 0;
    s_t_gap    = 0;
    s_t_relock = 0;
}

/* 标志连续保持 need_ms 才认可 */
static uint8_t confirm_flag(uint32_t *since, uint8_t present,
                            uint32_t need_ms, uint32_t now)
{
    if (!present) {
        *since = 0;
        return 0;
    }
    if (*since == 0u) {
        *since = (now == 0u) ? 1u : now;
        return 0;
    }
    return ((now - *since) >= need_ms) ? 1u : 0u;
}

/* 视觉新鲜 + 某标志持续确认。
 * 视觉一断就立刻把定时器清零，
 * 否则陈旧标志可能在恢复瞬间被误判为"已确认"。 */
static uint8_t confirm_vision_flag(uint32_t *since, uint32_t flag, uint32_t need_ms)
{
    uint8_t present = 0u;

    if (vision_ok() && ((vision_flags() & flag) != 0u)) {
        present = 1u;
    }
    return confirm_flag(since, present, need_ms, HAL_GetTick());
}

/* 下发目标（唯一的输出口） */
static void publish(float v, float omega, float dt)
{
    float left;
    float right;

    s_cmd_v = v;
    s_cmd_w = omega;
    Chassis_Apply(v, omega, dt, &left, &right);
    WheelSpeed_SetTargets(left, right);
}

/* ==========================================================================
 * Mode 切换
 * ======================================================================== */
static void mode_enter(RaceMode next)
{
    s_mode = next;
    s_mode_ms = HAL_GetTick();
    s_state_ms = s_mode_ms;
    s_stop_stable_ms = 0;
    clear_flag_timers();

    switch (next) {
    case RACE_MODE_STOP:
        Motion_Stop(0, 0);
        WheelSpeed_SetTargets(0.0f, 0.0f);
        break;
    case RACE_MODE_FINISH:
        WheelSpeed_SetTargets(0.0f, 0.0f);
        beep(300);
        break;
    default:
        break;
    }
}

/* ==========================================================================
 * Element 切换
 * ======================================================================== */
static void elem_enter(RaceElement e);

/* ---- 元素失败兜底（由表统一调用） ---- */
static void fail_to_line(void)
{
    elem_enter(RACE_ELEMENT_LINE);
}

static void ring_fail(void)
{
    beep(120);
    elem_enter(RACE_ELEMENT_LINE);
}

static void gap_fail(void)
{
    Alarm_Raise(ALARM_GAP_TIMEOUT);
    mode_enter(RACE_MODE_STOP);
}

/* ==========================================================================
 * 元素：CROSS（十字）
 *   标志确认后锁航向直行，跑够 CROSS_MIN_CM 且重新看到正常赛道
 *   才退出；找不到线就靠 CROSS_MAX_CM 强制退出（表里统一判）。
 * ======================================================================== */
static uint8_t cross_want(void)
{
    return confirm_vision_flag(&s_t_cross, VISION_FLAG_CROSS, CROSS_CONFIRM_MS);
}

static void cross_enter(void)
{
    s_elem_yaw = heading();
    s_elem_odom = Encoder_GetDistAvg();
}

static ElemResult cross_run(float dt, float *v, float *w)
{
    float travelled;
    uint8_t relock;

    travelled = Encoder_GetDistAvg() - s_elem_odom;

    /* 重新看到"正常赛道"（有 LINE 且不再是十字）并持续 CROSS_RELOCK_MS */
    relock = 0u;
    if (vision_ok() &&
        ((vision_flags() & VISION_FLAG_LINE) != 0u) &&
        ((vision_flags() & VISION_FLAG_CROSS) == 0u)) {
        relock = confirm_flag(&s_t_relock, 1u, CROSS_RELOCK_MS, HAL_GetTick());
    } else {
        (void)confirm_flag(&s_t_relock, 0u, CROSS_RELOCK_MS, HAL_GetTick());
    }

    if ((travelled >= CROSS_MIN_CM) && (relock != 0u)) {
        return ELEM_DONE;
    }

    Motion_YawHold(dt, V_CROSS_CM_S, wrap_pi(s_elem_yaw - heading()), yaw_rate(), v, w);
    return ELEM_STAY;
}

/* ==========================================================================
 * 元素：RING（环岛）
 *   三段：进环 18 cm → 沿环（累计转角 ≥ 320° 且看到线）→ 出环 22 cm。
 *   有视觉就跟预瞄点（曲率增益 0.85），没有就按 v/R 做圆周前馈。
 * ======================================================================== */
static uint8_t ring_want(void)
{
    return confirm_vision_flag(&s_t_ring, VISION_FLAG_RING_IN, RING_CONFIRM_MS);
}

static void ring_enter(void)
{
    s_elem_yaw = heading();
    s_elem_odom = Encoder_GetDistAvg();
    /* 进环方向：dev>0 说明赛道中心在右，需要右转 ⇒ 顺时针环 */
    s_ring_sign = (s_hold_dev >= 0.0f) ? -1.0f : 1.0f;
    s_ring_phase = RING_PHASE_ENTER;
    s_ring_phase_ms = HAL_GetTick();
    s_ring_progress = 0.0f;
    s_ring_exit_odom = 0.0f;
    s_prev_heading = heading();
}

static void ring_path(float v_nom, float gain, float dt, float *v, float *w)
{
    MotionPathIn in;

    if (s_hold_valid && vision_ok()) {
        in.v_nom_cm_s = v_nom;
        in.gain_scale = gain;
        in.dev = s_hold_dev;
        in.x_m = s_hold_x;
        in.y_m = s_hold_y;
        in.age_s = (float)(HAL_GetTick() - s_vision_ok_ms) / 1000.0f;
        in.v_now_cm_s = (Encoder_GetSpeedL() + Encoder_GetSpeedR()) * 0.5f;
        in.yaw_rate = yaw_rate();
        (void)Motion_FollowPath(&in, dt, v, w);
    } else {
        /* 环里看不到赛道：纯圆周前馈 ω = v/R，比盲打舵稳 */
        *v = v_nom;
        *w = s_ring_sign * (v_nom / RING_RADIUS_CM);
    }
}

static ElemResult ring_run(float dt, float *v, float *w)
{
    float dist;
    float travelled;

    dist = Encoder_GetDistAvg();
    travelled = dist - s_elem_odom;

    switch (s_ring_phase) {
    case RING_PHASE_ENTER:
        ring_path(V_RING_CM_S, 1.0f, dt, v, w);
        if (travelled >= RING_ENTER_CM) {
            s_ring_phase = RING_PHASE_FOLLOW;
            s_ring_phase_ms = HAL_GetTick();
        }
        return ELEM_STAY;

    case RING_PHASE_FOLLOW:
        ring_path(V_RING_CM_S, RING_PATH_GAIN, dt, v, w);
        if ((s_ring_progress >= (RING_EXIT_YAW_DEG * BOARD_DEG2RAD)) &&
            vision_ok() &&
            ((vision_flags() & VISION_FLAG_LINE) != 0u)) {
            s_ring_phase = RING_PHASE_EXIT;
            s_ring_phase_ms = HAL_GetTick();
            s_ring_exit_odom = dist;
        }
        return ELEM_STAY;

    case RING_PHASE_EXIT:
    default:
        /* 出环：反向给一点舵把车头掰回赛道方向 */
        *v = V_RING_CM_S;
        *w = -s_ring_sign * 0.5f * (V_RING_CM_S / RING_RADIUS_CM);
        if ((dist - s_ring_exit_odom) >= RING_EXIT_CM) {
            return ELEM_DONE;
        }
        return ELEM_STAY;
    }
}

/* ==========================================================================
 * 元素：GAP（160 cm 断路）
 *   断路里没有赛道，全靠入段航向保直行；跑够 GAP_TRAVEL_LEN_CM 且视觉恢复
 *   才回 LINE，超 GAP_MAX_CM 由表兜底报警停车（不许盲冲）。
 * ======================================================================== */
static uint8_t gap_want(void)
{
#if (GAP_BY_ODOM_ENABLE == 1)
    if (Encoder_GetDistAvg() >= GAP_ODOM_START_CM) {
        return 1u;
    }
#endif
    return confirm_vision_flag(&s_t_gap, VISION_FLAG_GAP, GAP_CONFIRM_MS);
}

static void gap_enter(void)
{
    s_elem_yaw = heading();
    s_elem_odom = Encoder_GetDistAvg();
}

static ElemResult gap_run(float dt, float *v, float *w)
{
    float travelled;
    float v_nom;

    travelled = Encoder_GetDistAvg() - s_elem_odom;
    v_nom = V_GAP_CM_S;

    if (travelled >= GAP_TRAVEL_LEN_CM) {
        if (vision_ok() && ((vision_flags() & VISION_FLAG_LINE) != 0u)) {
            return ELEM_DONE;
        }
        /* 已经跑够长度但还没看到线：低速往前摸，等视觉恢复 */
        v_nom = V_RECOVER_CM_S;
    }

    Motion_YawHold(dt, v_nom, wrap_pi(s_elem_yaw - heading()), yaw_rate(), v, w);
    return ELEM_STAY;
}

/* ==========================================================================
 * 元素表（按优先级排列：断路 > 十字 > 环岛）
 * ======================================================================== */
static const ElemOps k_ops_cross =
{
    RACE_ELEMENT_CROSS, "CROSS", cross_want, cross_enter, cross_run,
    0u, CROSS_MAX_CM, fail_to_line
};

static const ElemOps k_ops_ring =
{
    RACE_ELEMENT_RING, "RING", ring_want, ring_enter, ring_run,
    RING_MAX_TIME_MS, 0.0f, ring_fail
};

static const ElemOps k_ops_gap =
{
    RACE_ELEMENT_GAP, "GAP", gap_want, gap_enter, gap_run,
    0u, GAP_MAX_CM, gap_fail
};

static const ElemOps *elem_ops(RaceElement e)
{
    switch (e) {
    case RACE_ELEMENT_CROSS:
        return &k_ops_cross;
    case RACE_ELEMENT_RING:
        return &k_ops_ring;
    case RACE_ELEMENT_GAP:
        return &k_ops_gap;
    case RACE_ELEMENT_LINE:
    default:
        return 0;
    }
}

static const RaceElement k_priority[] =
{
    RACE_ELEMENT_GAP, RACE_ELEMENT_CROSS, RACE_ELEMENT_RING
};

#define ELEM_PRIORITY_COUNT 3u

static const RaceState k_elem_state[RACE_ELEMENT_COUNT] =
{
    RACE_STATE_LINE, RACE_STATE_CROSS, RACE_STATE_RING, RACE_STATE_GAP
};

/* 进入元素：集中所有"切元素要做的初始化"，避免散落 */
static void elem_enter(RaceElement e)
{
    const ElemOps *ops;

    s_elem = e;
    s_elem_ms = HAL_GetTick();
    s_state_ms = s_elem_ms;
    s_elem_odom = Encoder_GetDistAvg();
    Motion_Reset();
    clear_flag_timers();

    if (e == RACE_ELEMENT_LINE) {
        /* 元素结束点：后面 ELEMENT_MIN_GAP_CM 内不再识别新元素，防同一处抖动重复触发 */
        s_last_elem_odom = s_elem_odom;
        return;
    }

    ops = elem_ops(e);
    if ((ops != 0) && (ops->on_enter != 0)) {
        ops->on_enter();
    }
}

/* ==========================================================================
 * Mode: WAIT（等发车）
 * ======================================================================== */
static void mode_wait(float dt)
{
    uint32_t now;

    now = HAL_GetTick();
    publish(0.0f, 0.0f, dt);

    /* 两个灯：LED1 心跳，LED2 视觉在线 */
    BoardIO_LedSet(BOARD_LED_1, (uint8_t)(((now / 250u) & 1u) != 0u));
    BoardIO_LedSet(BOARD_LED_2, vision_ok());

    if (BoardIO_WasPressed(BOARD_KEY_START)) {
        if ((RACE_REQUIRE_VISION == 0) || (vision_ok() != 0u)) {
            Encoder_ResetOdom();
            Chassis_Init();
            Motion_Init();
            WheelSpeed_Reset();
            s_odom_yaw = 0.0f;
            s_hold_dev = 0.0f;
            s_hold_x = 0.0f;
            s_hold_y = 0.0f;
            s_hold_age_s = 0.0f;
            s_hold_valid = 0u;
            s_hold_yaw_valid = 0u;
            s_vision_ok_ms = now;
            s_race_start_ms = now;
            s_lap = 1;
            s_lap1_ms = 0;
            s_last_elem_odom = 0.0f;
            s_stop_req = 0;
            s_ring_progress = 0.0f;
            s_prev_heading = heading();
            Alarm_Clear();
            IMU_SetYawRad(0.0f);
            beep(80);
            elem_enter(RACE_ELEMENT_LINE);
            mode_enter(RACE_MODE_RUN);
        } else {
            beep(400);   /* 视觉没就绪，不让发车 */
        }
    }
}

/* ==========================================================================
 * Element: LINE（巡线 + 元素识别 + 圈数）
 * ======================================================================== */
static void line_step(float dt)
{
    uint32_t now;
    uint32_t age_ms;
    float    dist;
    float    v;
    float    w;
    uint8_t  fresh;
    MotionPathIn in;
    uint8_t  i;

    now = HAL_GetTick();
    dist = Encoder_GetDistAvg();
    fresh = vision_ok();

    if (s_stop_req || Alarm_IsActive()) {
        mode_enter(RACE_MODE_STOP);
        return;
    }

    /* --- 记住最后一帧可信的预瞄点 --- */
    if (fresh != 0u) {
        const VisionFrame *vf = Comm_GetVision();

        if (vf->point_valid != 0u) {
            s_hold_x = (float)vf->xP_mm / 1000.0f;
            s_hold_y = (float)vf->yP_mm / 1000.0f;
            s_hold_valid = 1u;
            /* 这一帧从"相机开始曝光"到"现在"已经过去了多久：
             * age_ms 是相机+链路，age_ms_local 是本地排队。
             * FFFF(未知) 时按 0 处理，只靠本地时间，不会把点推到车后。 */
            if (vf->age_ms != 0xFFFFu) {
                s_hold_age_s = (float)vf->age_ms / 1000.0f;
            } else {
                s_hold_age_s = 0.0f;
            }
        }
        s_hold_dev = vf->dev;
        s_vision_ok_ms = now;
        s_hold_yaw_valid = 0u;
    }
    age_ms = now - s_vision_ok_ms;

    /* 总延迟 = 帧自带年龄 + 本地已等待时间。
     * 纯追踪用它把预瞄点换算到"当前车体系"（110cm/s × 40ms ≈ 4.4cm）。 */
    in.gain_scale = 1.0f;
    in.dev = s_hold_dev;
    in.x_m = s_hold_x;
    in.y_m = s_hold_y;
    in.age_s = s_hold_age_s + ((float)age_ms / 1000.0f);
    in.v_now_cm_s = (Encoder_GetSpeedL() + Encoder_GetSpeedR()) * 0.5f;
    in.yaw_rate = yaw_rate();

    if ((fresh != 0u) && (s_hold_valid != 0u)) {
        in.v_nom_cm_s = s_v_base;
        (void)Motion_FollowPath(&in, dt, &v, &w);
    } else if ((age_ms <= (uint32_t)VISION_HOLD_MS) && (s_hold_valid != 0u)) {
        /* 短时丢线：沿用最后一帧预瞄点，降速 */
        in.v_nom_cm_s = V_RECOVER_CM_S;
        (void)Motion_FollowPath(&in, dt, &v, &w);
    } else if (age_ms <= (uint32_t)VISION_LOST_STOP_MS) {
        /* 长时间丢线：锁最后一次有视觉时的航向，低速找线 */
        if (s_hold_yaw_valid == 0u) {
            s_hold_yaw = heading();
            s_hold_yaw_valid = 1u;
        }
        Motion_YawHold(dt, V_RECOVER_CM_S,
                       wrap_pi(s_hold_yaw - heading()), yaw_rate(), &v, &w);
    } else {
        Alarm_Raise(ALARM_VISION_LOST);
        mode_enter(RACE_MODE_STOP);
        return;
    }

    /* --- 元素识别：先跑够距离，再按优先级逐条判 --- */
    if ((dist - s_last_elem_odom) > ELEMENT_MIN_GAP_CM) {
        for (i = 0; i < ELEM_PRIORITY_COUNT; i++) {
            const ElemOps *ops = elem_ops(k_priority[i]);

            if ((ops != 0) && (ops->want != 0) && (ops->want() != 0u)) {
                beep(40);
                elem_enter(ops->id);
                publish(v, w, dt);
                return;
            }
        }
    }

    /* --- 圈数 / 停车标志 --- */
    if ((vision_flags() & VISION_FLAG_STOP) != 0u) {
        s_lap1_ms = now - s_race_start_ms;
        mode_enter(RACE_MODE_STOP);
        return;
    }
    if (dist >= LAP_LENGTH_CM) {
        s_lap1_ms = now - s_race_start_ms;
        mode_enter(RACE_MODE_STOP);
        return;
    }

    publish(v, w, dt);
}

/* ==========================================================================
 * Mode: RUN —— 按当前元素分派
 * ======================================================================== */
static void element_step(float dt)
{
    const ElemOps *ops;
    float travelled;
    float v;
    float w;
    ElemResult r;

    ops = elem_ops(s_elem);
    if (ops == 0) {
        line_step(dt);
        return;
    }

    if (s_stop_req || Alarm_IsActive()) {
        mode_enter(RACE_MODE_STOP);
        return;
    }

    travelled = Encoder_GetDistAvg() - s_elem_odom;

    /* 统一兜底：超时 / 超里程，元素自己不用再写 */
    if ((ops->timeout_ms > 0u) && ((HAL_GetTick() - s_elem_ms) > ops->timeout_ms)) {
        if (ops->on_fail != 0) {
            ops->on_fail();
        }
        return;
    }
    if ((ops->max_cm > 0.0f) && (travelled >= ops->max_cm)) {
        if (ops->on_fail != 0) {
            ops->on_fail();
        }
        return;
    }

    v = 0.0f;
    w = 0.0f;
    r = ops->run(dt, &v, &w);

    if (r == ELEM_DONE) {
        elem_enter(RACE_ELEMENT_LINE);
        return;
    }

    publish(v, w, dt);
}

/* ==========================================================================
 * Mode: MANUAL（手动调试）
 *
 *   直接给左右轮目标，不经过 Chassis_Apply：
 *     - 不走差速解算，"输多少就是多少"，调内环/量死区时最直观；
 *     - 不看视觉、不看里程，摄像头没接也能用；
 *     - 但仍然受报警和急停键保护。
 * ======================================================================== */
static void mode_manual(float dt)
{
    float l;
    float r;
    float v;
    float w;

    /* 手动模式是台架模式：只让"超速"这种真实危险停车，
     * 视觉丢失 / 断路过里程 / 堵转 / 方向不一致 / 低压都不该打断调试
     * （它们要么与手动无关，要么正是你要查的东西）。急停键仍然有效。 */
    if ((s_stop_req != 0u) || (Alarm_GetCode() == ALARM_SPEED_OVER)) {
        s_manual_l = 0.0f;
        s_manual_r = 0.0f;
        mode_enter(RACE_MODE_STOP);
        return;
    }

    l = s_manual_l;
    r = s_manual_r;

    /* 左右目标反解成 (v, ω) 再走 publish：
     * 与正式比赛完全同一条链路 —— 差速解算、差速饱和回退、加速度限幅、内环 PI。
     * (l,r) -> (v,ω) -> (l,r) 是恒等变换，所以"给多少"和"正式跑多少"一致；
     * 唯一区别是手动目标也受 ACC_LIMIT_CM_S2 限速，不会阶跃。 */
    v = (l + r) * 0.5f;
    w = (r - l) / TRACK_WIDTH_CM;

    publish(v, w, dt);
}

/* ==========================================================================
 * Mode: STOP（停车并确认停稳）
 * ======================================================================== */
static void mode_stop(float dt)
{
    uint32_t now;

    now = HAL_GetTick();
    publish(0.0f, 0.0f, dt);

    /* 有故障就停在 STOP 里等人工处理，不往下走到 FINISH */
    if (Alarm_IsActive()) {
        return;
    }

    if ((BOARD_ABS(Encoder_GetSpeedL()) < SPEED_STOP_CM_S) &&
        (BOARD_ABS(Encoder_GetSpeedR()) < SPEED_STOP_CM_S)) {
        if (s_stop_stable_ms == 0u) {
            s_stop_stable_ms = (now == 0u) ? 1u : now;
        }
        if ((now - s_stop_stable_ms) >= RACE_STOP_DWELL_MS) {
#if (RACE_RUN_SECOND_LAP == 1)
            if ((s_lap == 1u) && (s_lap1_ms != 0u)) {
                /* 第二圈：低速重跑（盲盒/数独/红障停 5 s 由后续版本实现） */
                s_lap = 2u;
                Encoder_ResetOdom();
                s_last_elem_odom = 0.0f;
                s_stop_stable_ms = 0;
                s_prev_heading = heading();
                beep(100);
                elem_enter(RACE_ELEMENT_LINE);
                mode_enter(RACE_MODE_RUN);
                return;
            }
#endif
            mode_enter(RACE_MODE_FINISH);
        }
    } else {
        s_stop_stable_ms = 0;
    }
}

/* ==========================================================================
 * Mode: FINISH
 * ======================================================================== */
static void mode_finish(float dt)
{
    publish(0.0f, 0.0f, dt);

    BoardIO_LedSet(BOARD_LED_3, 0);
    BoardIO_LedSet(BOARD_LED_1, 1);

    /* 再次按发车键：复位，准备下一轮 */
    if (BoardIO_WasPressed(BOARD_KEY_START)) {
        Race_Init();
    }
}

/* ==========================================================================
 * 对外接口
 * ======================================================================== */
void Race_Init(void)
{
    s_mode = RACE_MODE_INIT;
    s_elem = RACE_ELEMENT_LINE;
    s_mode_ms = HAL_GetTick();
    s_elem_ms = s_mode_ms;
    s_state_ms = s_mode_ms;
    s_race_start_ms = 0;
    s_lap = 0;
    s_cmd_v = 0.0f;
    s_cmd_w = 0.0f;
    s_elem_odom = 0.0f;
    s_elem_yaw = 0.0f;
    s_last_elem_odom = 0.0f;
    s_ring_phase = RING_PHASE_ENTER;
    s_ring_phase_ms = 0;
    s_ring_sign = 1.0f;
    s_ring_progress = 0.0f;
    s_ring_exit_odom = 0.0f;
    s_prev_heading = 0.0f;
    s_hold_dev = 0.0f;
    s_hold_x = 0.0f;
    s_hold_y = 0.0f;
    s_hold_age_s = 0.0f;
    s_hold_valid = 0u;
    s_hold_yaw = 0.0f;
    s_hold_yaw_valid = 0u;
    s_vision_ok_ms = HAL_GetTick();
    s_odom_yaw = 0.0f;
    s_stop_stable_ms = 0;
    s_lap1_ms = 0;
    s_stop_req = 0;
    clear_flag_timers();

    Motion_Init();
    WheelSpeed_SetTargets(0.0f, 0.0f);
    mode_enter(RACE_MODE_WAIT);
}

void Race_Update(float dt)
{
    float h_now;
    float d_yaw;

    /* 没有陀螺时用轮速差积分一个航向出来 */
    s_odom_yaw += ((Encoder_GetSpeedR() - Encoder_GetSpeedL()) / TRACK_WIDTH_CM) * dt;
    s_odom_yaw = wrap_pi(s_odom_yaw);

    /* 环岛累计转角：用相邻两拍的航向差累加（差值很小，不会被 ±π 卷绕坑到） */
    h_now = heading();
    d_yaw = wrap_pi(h_now - s_prev_heading);
    s_prev_heading = h_now;
    if ((s_mode == RACE_MODE_RUN) && (s_elem == RACE_ELEMENT_RING)) {
        s_ring_progress += d_yaw * s_ring_sign;
    }

    /* 行驶中 LED3 常亮 */
    BoardIO_LedSet(BOARD_LED_3, (s_mode == RACE_MODE_RUN) ? 1u : 0u);

    /* 随时可用的急停键 */
    if (BoardIO_WasPressed(BOARD_KEY_AUX1)) {
        s_stop_req = 1;
    }

    switch (s_mode) {
    case RACE_MODE_INIT:
        mode_enter(RACE_MODE_WAIT);
        break;
    case RACE_MODE_WAIT:
        mode_wait(dt);
        break;
    case RACE_MODE_RUN:
        element_step(dt);
        break;
    case RACE_MODE_STOP:
        mode_stop(dt);
        break;
    case RACE_MODE_FINISH:
        mode_finish(dt);
        break;
    case RACE_MODE_MANUAL:
        mode_manual(dt);
        break;
    default:
        mode_enter(RACE_MODE_STOP);
        break;
    }
}

void Race_RequestStop(void)
{
    s_stop_req = 1;
}

void Race_EnterManual(void)
{
    s_manual_l = 0.0f;
    s_manual_r = 0.0f;
    s_stop_req = 0u;
    s_lap = 0u;
    s_lap1_ms = 0u;
    s_last_elem_odom = 0.0f;
    s_ring_progress = 0.0f;

    /* 手动调试时"视觉丢失"这类报警不该挡住操作，清掉 */
    Alarm_Clear();
    Motion_Stop(0, 0);
    WheelSpeed_Reset();
    Chassis_Init();

    s_elem = RACE_ELEMENT_LINE;
    mode_enter(RACE_MODE_MANUAL);
}

void Race_ExitManual(void)
{
    Race_Init();
}

void Race_SetManualSpeed(float left_cm_s, float right_cm_s)
{
    s_manual_l = BOARD_CLAMP(left_cm_s, -SPEED_MAX_CM_S, SPEED_MAX_CM_S);
    s_manual_r = BOARD_CLAMP(right_cm_s, -SPEED_MAX_CM_S, SPEED_MAX_CM_S);
}

void Race_GetManualSpeed(float *left_cm_s, float *right_cm_s)
{
    if (left_cm_s != 0) {
        *left_cm_s = s_manual_l;
    }
    if (right_cm_s != 0) {
        *right_cm_s = s_manual_r;
    }
}

uint8_t Race_IsManual(void)
{
    return (s_mode == RACE_MODE_MANUAL) ? 1u : 0u;
}

void Race_SetBaseSpeed(float cm_s)
{
    s_v_base = BOARD_CLAMP(cm_s, 20.0f, SPEED_MAX_CM_S);
}

RaceState Race_GetState(void)
{
    switch (s_mode) {
    case RACE_MODE_INIT:
        return RACE_STATE_INIT;
    case RACE_MODE_WAIT:
        return RACE_STATE_WAIT_START;
    case RACE_MODE_STOP:
        return RACE_STATE_STOP;
    case RACE_MODE_FINISH:
        return RACE_STATE_FINISH;
    case RACE_MODE_MANUAL:
        return RACE_STATE_MANUAL;
    case RACE_MODE_RUN:
    default:
        return k_elem_state[s_elem];
    }
}

static const char *k_state_names[] =
{
    "INIT", "WAIT", "LINE", "CROSS", "RING", "GAP", "STOP", "FINISH", "MANUAL"
};

const char *Race_StateName(RaceState state)
{
    if ((uint8_t)state > (uint8_t)RACE_STATE_MANUAL) {
        return "?";
    }
    return k_state_names[(uint8_t)state];
}

uint8_t Race_IsRunning(void)
{
    return (s_mode == RACE_MODE_RUN) ? 1u : 0u;
}

RaceMode Race_GetMode(void)
{
    return s_mode;
}

const char *Race_ModeName(RaceMode mode)
{
    switch (mode) {
    case RACE_MODE_INIT:
        return "INIT";
    case RACE_MODE_WAIT:
        return "WAIT";
    case RACE_MODE_RUN:
        return "RUN";
    case RACE_MODE_STOP:
        return "STOP";
    case RACE_MODE_FINISH:
        return "FINISH";
    case RACE_MODE_MANUAL:
        return "MANUAL";
    default:
        return "?";
    }
}

RaceElement Race_GetElement(void)
{
    return s_elem;
}

const char *Race_ElementName(RaceElement elem)
{
    switch (elem) {
    case RACE_ELEMENT_LINE:
        return "LINE";
    case RACE_ELEMENT_CROSS:
        return "CROSS";
    case RACE_ELEMENT_RING:
        return "RING";
    case RACE_ELEMENT_GAP:
        return "GAP";
    default:
        return "?";
    }
}

const char *Race_GetMotionName(void)
{
    return Motion_Name(Motion_Current());
}

float Race_GetDistanceCm(void)
{
    return Encoder_GetDistAvg();
}

float Race_GetElementDistanceCm(void)
{
    return Encoder_GetDistAvg() - s_elem_odom;
}

uint32_t Race_GetLapTimeMs(void)
{
    if (s_lap1_ms != 0u) {
        return s_lap1_ms;
    }
    if (s_mode == RACE_MODE_RUN) {
        return HAL_GetTick() - s_race_start_ms;
    }
    return 0u;
}

uint32_t Race_GetStateTimeMs(void)
{
    return HAL_GetTick() - s_state_ms;
}

uint8_t Race_GetLap(void)
{
    return s_lap;
}

float Race_GetCmdSpeed(void)
{
    return s_cmd_v;
}

float Race_GetCmdOmega(void)
{
    return s_cmd_w;
}
