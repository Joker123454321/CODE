/**
  ******************************************************************************
  * @file    motion.h
  * @brief   运动原语（M2 的第三层）：把"该干什么"翻译成 (v, ω)
  *
  *          三层结构里的分工：
  *            race.c   Mode   ：运行/停车/完成，仲裁与安全
  *            race.c   Element：十字/环岛/断路…（表驱动，带统一超时兜底）
  *            motion.c Motion ：**本文件**，只有四种原语
  *
  *          为什么原语要独立成层：
  *            - 十字和断路其实是同一个原语（YAW_HOLD），只是进入/退出判据不同；
  *            - "红障精准停车"将来是 MOTION_STOP 的变体，不是新状态；
  *            - 原语是唯一的 (v,ω) 出口，调参和替换控制器只改这一层。
  ******************************************************************************
  */
#ifndef _MOTION_H_
#define _MOTION_H_

#include <stdint.h>

typedef enum
{
    MOTION_STOP = 0,      /* 目标归零（停车/故障） */
    MOTION_PATH,          /* 跟踪预瞄点（纯追踪，或退回 dev-PID） */
    MOTION_YAW_HOLD       /* 保航向直行（十字/断路盲区） */
} MotionKind;

/** 巡线原语的输入。字段多但都是"当场能拿到的事实"，不做隐藏状态。 */
typedef struct
{
    float v_nom_cm_s;   /* 名义车速（曲率限速只会往下压） */
    float gain_scale;   /* 曲率增益，正常 1.0，环岛内 0.85 */
    float dev;          /* 兼容量：PURSUIT_ENABLE=0 时才用（车偏左为正） */
    float x_m;          /* 预瞄点：前向，米 */
    float y_m;          /* 预瞄点：左向，米 */
    float age_s;        /* 该帧总年龄，秒 */
    float v_now_cm_s;   /* 实测车速（延迟补偿用） */
    float yaw_rate;     /* 实测角速度（延迟补偿 + 角速度环） */
} MotionPathIn;

void Motion_Init(void);
/** 切换原语/进入元素时调用：清纯追踪与航向环的积分 */
void Motion_Reset(void);
/** 当前正在用的原语（调试用） */
MotionKind Motion_Current(void);
const char *Motion_Name(MotionKind kind);

/** 原语 1：跟踪预瞄点。返回是否得到有效输出（无效时 v=0,w=0） */
uint8_t Motion_FollowPath(const MotionPathIn *in, float dt, float *v_out, float *w_out);

/** 原语 2：保航向。yaw_err = 目标航向 - 当前航向（已归一化到 ±π） */
void Motion_YawHold(float dt, float v_nom_cm_s, float yaw_err_rad,
                    float yaw_rate, float *v_out, float *w_out);

/** 原语 3：停车 */
void Motion_Stop(float *v_out, float *w_out);

#endif /* _MOTION_H_ */
