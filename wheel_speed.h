/**
  ******************************************************************************
  * @file    wheel_speed.h
  * @brief   轮速闭环（内环）：目标轮速 → PWM
  *
  *          两侧各一个增量式 PI，输出 PWM 增量并累加、限幅。
  ******************************************************************************
  */
#ifndef _WHEEL_SPEED_H_
#define _WHEEL_SPEED_H_

/** 初始化（写增益、清状态） */
void WheelSpeed_Init(void);

/** 发布目标轮速（cm/s，前进为正）。内部用极短临界区成对写入 */
void WheelSpeed_SetTargets(float left_cm_s, float right_cm_s);

/** 读回当前目标 */
void WheelSpeed_GetTargets(float *left_cm_s, float *right_cm_s);

/** 内环单拍：读反馈 -> PI -> 累加 -> 限幅 -> 输出 PWM。只在 TIM6 中断（100 Hz）里调用 */
void WheelSpeed_Update(void);

/** 立刻停机：PWM 归零并复位 PI 状态 */
void WheelSpeed_Stop(void);

/** 复位 PI 状态（不清目标） */
void WheelSpeed_Reset(void);

/** 在线改增益 */
void WheelSpeed_SetGains(float kp, float ki, float kd);

/** 读回当前增益 */
void WheelSpeed_GetGains(float *kp, float *ki, float *kd);


/* ---- 调试量：给 VOFA 看 PWM / 误差 / 本拍增量 ---- */
float WheelSpeed_GetPwmL(void);
float WheelSpeed_GetPwmR(void);
float WheelSpeed_GetErrL(void);      /* 目标 - 实测，cm/s */
float WheelSpeed_GetErrR(void);
float WheelSpeed_GetDeltaL(void);    /* 本拍实际生效的 PWM 增量 */
float WheelSpeed_GetDeltaR(void);

#endif /* _WHEEL_SPEED_H_ */