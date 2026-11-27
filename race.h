/**
  ******************************************************************************
  * @file    race.h
  * @brief   赛道决策层：Mode × Element × Motion 三层结构
  *
  *          ┌─ Mode（本文件的 RACE_MODE_*）──────────────────────────────┐
  *          │  INIT / WAIT / RUN / STOP / FINISH                        │
  *          │  只负责：发车、仲裁（急停/报警/视觉来源）、停车、完成      │
  *          └───────────────────────────────────────────────────────────┘
  *                              │ RUN 时按几何进入某个元素
  *          ┌─ Element（表驱动，race.c 的 k_elem_ops[]）───────────────┐
  *          │  LINE / CROSS / RING / GAP                                │
  *          │  每个元素 = { 进入谓词, 进入动作, 单拍逻辑, 超时, 最大里程, │
  *          │               失败兜底 }                                   │
  *          │  ⚠ 超时/最大里程由本层**统一**执行，元素只写正常逻辑，      │
  *          │    以后加元素不会再出现"某个状态卡死冲出去"。              │
  *          └───────────────────────────────────────────────────────────┘
  *                              │ 元素只选原语，不直接算 PWM
  *          ┌─ Motion（motion.c）───────────────────────────────────────┐
  *          │  PATH（纯追踪）/ YAW_HOLD / STOP                          │
  *          └───────────────────────────────────────────────────────────┘
  *
  *          对外保留旧的 RaceState（INIT/WAIT/LINE/CROSS/RING/GAP/STOP/FINISH）
  *          与 Race_GetState()，它是三层结构的**投影**，所以旧的调试脚本、
  *          VOFA 通道、无线 S 命令都不用改。
  *
  *          投影规则：
  *            Mode WAIT   → RACE_STATE_WAIT_START
  *            Mode RUN    → 当前元素（LINE/CROSS/RING/GAP）
  *            Mode STOP   → RACE_STATE_STOP
  *            Mode FINISH → RACE_STATE_FINISH
  ******************************************************************************
  */
#ifndef _RACE_H_
#define _RACE_H_

#include <stdint.h>

/* ---------------- 兼容层：旧的对外状态（投影结果） ---------------- */
typedef enum
{
    RACE_STATE_INIT = 0,
    RACE_STATE_WAIT_START,
    RACE_STATE_LINE,
    RACE_STATE_CROSS,
    RACE_STATE_RING,
    RACE_STATE_GAP,
    RACE_STATE_STOP,
    RACE_STATE_FINISH,
    RACE_STATE_MANUAL      /* 手动调试：不需要视觉，直接给左右轮目标 */
} RaceState;

/* ---------------- 第一层：Mode ---------------- */
typedef enum
{
    RACE_MODE_INIT = 0,
    RACE_MODE_WAIT,
    RACE_MODE_RUN,
    RACE_MODE_STOP,
    RACE_MODE_FINISH,
    RACE_MODE_MANUAL
} RaceMode;

/* ---------------- 第二层：Element ---------------- */
typedef enum
{
    RACE_ELEMENT_LINE = 0,
    RACE_ELEMENT_CROSS,
    RACE_ELEMENT_RING,
    RACE_ELEMENT_GAP,
    RACE_ELEMENT_COUNT
} RaceElement;

/** 初始化（清状态，进 WAIT） */
void Race_Init(void);

/** 100 Hz 调用：状态推进 + 下发轮速目标。
  * CONTROL_RACE_IN_ISR=1 时由 TIM6 中断调用，=0 时由主循环调用。 */
void Race_Update(float dt);

/** 外部强制停车（报警 / 无线命令） */
void Race_RequestStop(void);

/** 在线改巡线基础速度（cm/s，弯道限速按曲率自动跟） */
void Race_SetBaseSpeed(float cm_s);

/* ---------------- 手动调试模式（无摄像头也能试电机/整定内环） ---------------- */

/** 进入手动模式：清报警与状态机，左右目标先置 0。整个过程不需要视觉 */
void Race_EnterManual(void);
/** 退出手动模式，回到等待发车 */
void Race_ExitManual(void);
/** 给左右轮目标（cm/s，前进为正，内部按 SPEED_MAX 限幅） */
void Race_SetManualSpeed(float left_cm_s, float right_cm_s);
/** 读回当前手动目标，供增量修改（只改一侧时用） */
void Race_GetManualSpeed(float *left_cm_s, float *right_cm_s);
uint8_t Race_IsManual(void);

/* ---------------- 投影 / 兼容接口 ---------------- */
RaceState    Race_GetState(void);
const char  *Race_StateName(RaceState state);
uint8_t      Race_IsRunning(void);

/* ---------------- 三层各自的调试接口 ---------------- */
RaceMode     Race_GetMode(void);
const char  *Race_ModeName(RaceMode mode);
RaceElement  Race_GetElement(void);
const char  *Race_ElementName(RaceElement elem);
const char  *Race_GetMotionName(void);

/* ---------------- 里程 / 圈 / 速度 ---------------- */
float        Race_GetDistanceCm(void);
float        Race_GetElementDistanceCm(void);
uint32_t     Race_GetLapTimeMs(void);
uint32_t     Race_GetStateTimeMs(void);
uint8_t      Race_GetLap(void);
float        Race_GetCmdSpeed(void);
float        Race_GetCmdOmega(void);

#endif /* _RACE_H_ */
