/**
  ******************************************************************************
  * @file    pursuit.h
  * @brief   纯追踪（Pure Pursuit）：预瞄点 → 曲率 κ → 前馈角速度 ω
  *
  *          输入是图像组给的预瞄点（后轴坐标系，米，前/左为正）和它的年龄；
  *          输出是"规划车速 + 目标角速度"，差速解算和轮速环都在下游。
  *
  *          三步（缺一不可）：
  *            1) **延迟补偿**：帧是 age 秒前的车体位姿。用车体在这段时间里的
  *               平移 (v·age) 和旋转 (ω·age) 把预瞄点换算到"当前车体坐标系"。
  *               110 cm/s × 40 ms = 4.4 cm，不做这一步，增益怎么调都会过冲。
  *            2) **曲率**：κ = 2·yP / (xP² + yP²)，左转为正（纯追踪标准式）。
  *            3) **曲率限速 + 前馈**：v = min(v_nom, √(a_lat/κ_cm))，
  *               ω_ff = (v/100)·κ，再叠一个角速度环把滑移/地面差异吃掉。
  *
  *          ⚠ 量纲（这里最容易错）：
  *               κ 用 1/m，v 用 cm/s，a_lat 用 cm/s²
  *               a = v²·κ  ⇒  v = √(a_lat / κ_cm) = √(a_lat × 100 / κ_m)
  *               ω = v_m · κ_m = (v_cm / 100) · κ_m
  ******************************************************************************
  */
#ifndef _PURSUIT_H_
#define _PURSUIT_H_

#include <stdint.h>

/** 一拍纯追踪的完整中间量，全部留给 VOFA/无线调试看 */
typedef struct
{
    float x_m;        /* 延迟补偿后的预瞄点：前向，m */
    float y_m;        /* 延迟补偿后的预瞄点：左向，m */
    float kappa;      /* 规划曲率，1/m，左转为正 */
    float v_limit_cm_s; /* 曲率限速结果 */
    float v_cm_s;     /* 最终规划车速（= min(名义, 限速)） */
    float omega_ff;   /* 前馈角速度 rad/s */
    float omega;      /* 最终角速度 rad/s（含角速度环与限幅） */
    uint8_t valid;    /* 1 = 本拍有有效输出 */
} PursuitOut;

void Pursuit_Init(void);
/** 切原语/切元素时清积分，避免把上一个弯的积分带过去 */
void Pursuit_Reset(void);

/** 单拍更新。
  *   x_m, y_m        : 预瞄点（后轴坐标，米，前/左为正）
  *   age_s           : 该帧的总年龄（秒）= 本地接收间隔 + 帧自身 age_ms
  *   v_now_cm_s      : 当前实测车速（延迟补偿用）
  *   yaw_rate_rad_s  : 当前实测角速度（延迟补偿 + 角速度环用）
  *   v_nom_cm_s      : 名义车速（曲率限速只会往下压）
  *   gain_scale      : 曲率增益（环岛内在用 0.85）
  *   out             : 输出（out->valid 为 0 时其余字段无意义）
  *   返回 1 表示有效。 */
uint8_t Pursuit_Step(float x_m, float y_m, float age_s,
                     float v_now_cm_s, float yaw_rate_rad_s,
                     float v_nom_cm_s, float gain_scale,
                     PursuitOut *out);

/** 在线改三个可调参数（无线 P,l / P,y / P,z 命令）：
  *   lat_acc_cm_s2 侧向加速度上限，直接决定弯道能跑多快
  *   rate_kp/rate_ki 角速度环增益（Ki 是"每秒"口径） */
void Pursuit_SetTuning(float lat_acc_cm_s2, float rate_kp, float rate_ki);
void Pursuit_GetTuning(float *lat_acc_cm_s2, float *rate_kp, float *rate_ki);

/** 最近一次输出（调试用，避免上层自己存） */
const PursuitOut *Pursuit_GetLast(void);

#endif /* _PURSUIT_H_ */
