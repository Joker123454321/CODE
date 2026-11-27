/**
  ******************************************************************************
  * @file    control.c
  * @brief   顶层调度实现
  *
  *          初始化顺序是有讲究的：
  *            1) NEUQ_Debug_init()  先有 printf，库里的驱动才敢用 printf 调试
  *            2) NEUQ_Delay_init()  库里的延时（IMU 初始化要用）
  *            3) 串口 / IO / 电机 / 编码器  底层外设
  *            4) 内环 / 外环 / 报警 / IMU / 状态机
  *            5) NEUQ_PIT_init_ms() 最后开 10 ms 中断，避免中断里访问还没初始化好的外设
  ******************************************************************************
  */
#include <stdio.h>

#include "NEUQ_lib_include.h"

#include "board_config.h"
#include "alarm.h"
#include "board_io.h"
#include "chassis.h"
#include "comm.h"
#include "control.h"
#include "encoder.h"
#include "imu.h"
#include "line_follow.h"
#include "motor.h"
#include "pursuit.h"
#include "race.h"
#include "wheel_speed.h"

static volatile uint32_t s_tick_count = 0;
static volatile uint8_t  s_tick_flag = 0;
static uint32_t s_debug_last_ms = 0;
static uint32_t s_feedback_last_ms = 0;
static uint32_t s_stream_frames = 0;   /* 已发出的 VOFA 帧数（S 命令里用 J 显示） */

/* 现场可调的三个外环倍数 */
static float s_kp_scale = 1.0f;
static float s_ki_scale = 1.0f;
static float s_kd_scale = 1.0f;

/* 基础车速（P,v 改，Q 回读） */
static float s_base_speed = V_LINE_CM_S;

/* 堵转检测 */
static uint16_t s_stall_cnt_l = 0;
static uint16_t s_stall_cnt_r = 0;

/* 方向守卫：目标与实测长期反向 = 电机方向或编码器符号不一致（闭环会跑飞） */
static uint16_t s_dirmis_cnt_l = 0;
static uint16_t s_dirmis_cnt_r = 0;

/* ==========================================================================
 * 健康检查：超速 / 堵转 / 低压
 * ======================================================================== */
static void control_health_check(void)
{
    float sl;
    float sr;
    float tl;
    float tr;
    float pwml;
    float pwmr;

    sl = Encoder_GetSpeedL();
    sr = Encoder_GetSpeedR();
    WheelSpeed_GetTargets(&tl, &tr);
    pwml = WheelSpeed_GetPwmL();
    pwmr = WheelSpeed_GetPwmR();

    if ((BOARD_ABS(sl) > SPEED_MAX_CM_S * 1.2f) ||
        (BOARD_ABS(sr) > SPEED_MAX_CM_S * 1.2f)) {
        Alarm_Raise(ALARM_SPEED_OVER);
    }

    /* 手动调试时下面两个判据必然误报：调方向时目标与实测本来就反，
     * 顶住轮子量死区时就是堵转。手动模式跳过并清计数。 */
    if (Race_IsManual() != 0u) {
        s_stall_cnt_l = 0u;
        s_stall_cnt_r = 0u;
        s_dirmis_cnt_l = 0u;
        s_dirmis_cnt_r = 0u;
        return;
    }

    /* 给了很大 PWM、目标也不为 0，但轮子基本不动 → 堵转/断线 */
    if ((BOARD_ABS(tl) > 10.0f) && (BOARD_ABS(pwml) > 6000.0f) && (BOARD_ABS(sl) < 2.0f)) {
        if (s_stall_cnt_l < 0xFFFFu) {
            s_stall_cnt_l++;
        }
    } else {
        s_stall_cnt_l = 0;
    }

    if ((BOARD_ABS(tr) > 10.0f) && (BOARD_ABS(pwmr) > 6000.0f) && (BOARD_ABS(sr) < 2.0f)) {
        if (s_stall_cnt_r < 0xFFFFu) {
            s_stall_cnt_r++;
        }
    } else {
        s_stall_cnt_r = 0;
    }

    if ((s_stall_cnt_l > 50u) || (s_stall_cnt_r > 50u)) {
        Alarm_Raise(ALARM_MOTOR_STALL);
    }

    /* 方向守卫：明显正向目标却实测反向（或反之），持续 0.5 s 就报警停车。
     * 这种不一致在闭环下是正反馈，几拍之内就会跑飞，必须尽早拦住。 */
    if (((tl > 10.0f) && (sl < -5.0f)) || ((tl < -10.0f) && (sl > 5.0f))) {
        if (s_dirmis_cnt_l < 0xFFFFu) {
            s_dirmis_cnt_l++;
        }
    } else {
        s_dirmis_cnt_l = 0;
    }

    if (((tr > 10.0f) && (sr < -5.0f)) || ((tr < -10.0f) && (sr > 5.0f))) {
        if (s_dirmis_cnt_r < 0xFFFFu) {
            s_dirmis_cnt_r++;
        }
    } else {
        s_dirmis_cnt_r = 0;
    }

    if ((s_dirmis_cnt_l > 50u) || (s_dirmis_cnt_r > 50u)) {
        Alarm_Raise(ALARM_DIR_MISMATCH);
    }

#if (BATTERY_CHECK_ENABLE == 1)
    {
        float vbat = BoardIO_BatteryVolt();
        if ((vbat > 1.0f) && (vbat < BATTERY_LOW_V)) {
            Alarm_Raise(ALARM_BATTERY_LOW);
        }
    }
#endif
}

/* ==========================================================================
 * 无线调试：调参 / 状态 / 复位
 * ======================================================================== */
static void control_handle_serial(void)
{
    char  key;
    float value;
    char  cmd;
    char  buf[112];

    char ebuf[48];

    while (Comm_TakeTune(&key, &value)) {
        /* 回显：确认命令真的被解析了（值按 x100 打印，microlib 不支持 %f） */
        (void)snprintf(ebuf, sizeof(ebuf), "PK,%c,%d\r\n", key, (int)(value * 100.0f));
        Comm_SendText(ebuf);

        switch (key) {
        /* ---- 车速 ---- */
        case 'v':
            s_base_speed = value;
            Race_SetBaseSpeed(value);
            break;

        /* ---- 内环（轮速 PI） ---- */
        case 'k': {
            float kp;
            float ki;
            float kd;

            WheelSpeed_GetGains(&kp, &ki, &kd);
            WheelSpeed_SetGains(value, ki, kd);
            break;
        }
        case 'u': {
            float kp;
            float ki;
            float kd;

            WheelSpeed_GetGains(&kp, &ki, &kd);
            WheelSpeed_SetGains(kp, value, kd);
            break;
        }


        /* ---- 纯追踪：侧向加速度上限 + 角速度环 ---- */
        case 'l': {
            float lat;
            float rkp;
            float rki;

            Pursuit_GetTuning(&lat, &rkp, &rki);
            Pursuit_SetTuning(value, rkp, rki);
            LineFeed_SetLatAccMax(value);
            break;
        }
        case 'y': {
            float lat;
            float rkp;
            float rki;

            Pursuit_GetTuning(&lat, &rkp, &rki);
            Pursuit_SetTuning(lat, value, rki);
            break;
        }
        case 'z': {
            float lat;
            float rkp;
            float rki;

            Pursuit_GetTuning(&lat, &rkp, &rki);
            Pursuit_SetTuning(lat, rkp, value);
            break;
        }

        /* ---- 偏差外环增益倍数（PURSUIT_ENABLE=0 时才有意义） ---- */
        case 'p':
            s_kp_scale = value;
            LineFeed_SetGainScale(s_kp_scale, s_ki_scale, s_kd_scale);
            break;
        case 'i':
            s_ki_scale = value;
            LineFeed_SetGainScale(s_kp_scale, s_ki_scale, s_kd_scale);
            break;
        case 'd':
            s_kd_scale = value;
            LineFeed_SetGainScale(s_kp_scale, s_ki_scale, s_kd_scale);
            break;

        default:
            break;
        }
    }

    /* W,<key>,<value>：手动电机目标。不在手动模式时自动进入（台架调试方便） */
    while (Comm_TakeMotor(&key, &value)) {
        float ml;
        float mr;

        if (Race_IsManual() == 0u) {
            Race_EnterManual();
        }
        Race_GetManualSpeed(&ml, &mr);

        (void)snprintf(ebuf, sizeof(ebuf), "WM,%c,%d\r\n", key, (int)(value * 100.0f));
        Comm_SendText(ebuf);

        switch (key) {
        case 'l':
            Race_SetManualSpeed(value, mr);
            break;
        case 'r':
            Race_SetManualSpeed(ml, value);
            break;
        case 'b':
            Race_SetManualSpeed(value, value);
            break;
        default:
            break;
        }
    }

    cmd = Comm_TakeCommand();
    if (cmd == 'H') {
        Comm_SendText("PH,v,k,u,l,y,z,p,i,d | W,l/r/b | S Q M X R\r\n");
    } else if (cmd == 'M') {
        Race_EnterManual();
        BoardIO_Buzzer(60);
    } else if (cmd == 'X') {
        Race_ExitManual();
        BoardIO_Buzzer(60);
    } else if (cmd == 'S') {
        /* 末尾两个字段（追加，旧的按前几段解析的脚本不受影响）：
         *   G<tilt>  上电时测到的车体倾角（度），正常平放 < 5°
         *   J<n>     已经发出的 VOFA 帧数：在涨说明固件在发，
         *            不动就看是不是没跑到发送那步（卡在某个状态/报警） */
        (void)snprintf(buf, sizeof(buf),
                       "ST,%s,L%d,D%d,T%d,V%d,A%s,G%d,J%d\r\n",
                       Race_StateName(Race_GetState()),
                       (int)Race_GetLap(),
                       (int)Race_GetDistanceCm(),
                       (int)Race_GetLapTimeMs(),
                       (int)Comm_GetVision()->frames,
                       Alarm_Name(Alarm_GetCode()),
                       (int)IMU_GetTiltDeg(),
                       (int)s_stream_frames);
        Comm_SendText(buf);

        /* 再补一行调试口统计：B<收到字节数> L<解析行数>。
         * 发命令没反应时先看这两个数：B 不涨 = 字节没到；B 涨 L 不涨 = 行结束符不对。 */
        {
            uint32_t rb;
            uint32_t ln;

            Comm_GetDebugStats(&rb, &ln);
            (void)snprintf(buf, sizeof(buf), "DBG,B%d,L%d\r\n", (int)rb, (int)ln);
        }
        Comm_SendText(buf);
    } else if (cmd == 'Q') {
        /* 回读当前调参值。microlib 不支持 %f，所以增益按 ×100 的整数打印：
         *   800 表示 8.00   250 表示 2.50 */
        float kp;
        float ki;
        float kd;
        float lat;
        float rkp;
        float rki;

        WheelSpeed_GetGains(&kp, &ki, &kd);
        Pursuit_GetTuning(&lat, &rkp, &rki);
        (void)snprintf(buf, sizeof(buf),
                       "QN,K%d,U%d,L%d,Y%d,Z%d,V%d\r\n",
                       (int)(kp * 100.0f),
                       (int)(ki * 100.0f),
                       (int)lat,
                       (int)(rkp * 100.0f),
                       (int)(rki * 100.0f),
                       (int)s_base_speed);
        Comm_SendText(buf);
    } else if (cmd == 'R') {
        Alarm_Clear();
        Race_Init();
        Chassis_Init();
        WheelSpeed_Reset();
        BoardIO_Buzzer(60);
    } else {
        /* 没有命令 */
    }
}

/* ==========================================================================
 * 反向反馈 TYPE=03：把 (圈数, 里程, 航向, 车速) 回传给香橙派
 *
 *   图像侧的路障状态机需要"第几圈"，而圈数只有主板有。
 *   周期 FEEDBACK_PERIOD_MS，放在主循环而不是中断里。
 * ======================================================================== */
#if (FEEDBACK_ENABLE == 1)
static void control_send_feedback(void)
{
    uint32_t now;
    int32_t  dist_mm;
    float    dist_cm;
    float    speed_cm_s;

    now = HAL_GetTick();
    if ((now - s_feedback_last_ms) < FEEDBACK_PERIOD_MS) {
        return;
    }
    s_feedback_last_ms = now;

    dist_cm = Encoder_GetDistAvg();
    if (dist_cm > 2147483.0f) {
        dist_cm = 2147483.0f;          /* int32 毫米上限，防止溢出 */
    }
    dist_mm = (int32_t)(dist_cm * 10.0f);
    speed_cm_s = (Encoder_GetSpeedL() + Encoder_GetSpeedR()) * 0.5f;

    Comm_SendFeedback(Race_GetLap(), dist_mm, IMU_GetYawRad(), speed_cm_s);
}
#endif /* FEEDBACK_ENABLE */

/* ==========================================================================
 * VOFA+ 波形：20 通道 JustFloat（顺序与 README 第 7.2 节的表一致）
 *
 *   0/1  左轮 目标 / 实测轮速 (cm/s)
 *   2/3  右轮 目标 / 实测轮速 (cm/s)
 *   4/5  左轮 / 右轮 PWM 输出 (-10000~10000)
 *   6/7  左轮 / 右轮 速度误差 目标-实测 (cm/s)   <- 内环 PI 的输入
 *   8/9  左轮 / 右轮 本拍 PWM 增量               <- 内环 PI 的输出
 *  10    规划车速 (cm/s)      11 下发角速度 ω (rad/s)
 *  12    航向 yaw (rad)       13 投影状态 0~7
 *  14    视觉偏差 dev         15/16 预瞄点 xP/yP (mm)
 *  17    规划曲率 κ (1/m)     18 曲率限速 (cm/s)
 *  19    上电测得的车体倾角 (度)
 * ======================================================================== */
#if (DEBUG_STREAM_ENABLE == 1)
static void control_debug_stream(void)
{
    uint32_t now;
    float    ch[DEBUG_STREAM_CHANNELS];
    float    tl;
    float    tr;

    now = HAL_GetTick();
    if ((now - s_debug_last_ms) < DEBUG_STREAM_PERIOD_MS) {
        return;
    }
    s_debug_last_ms = now;

    WheelSpeed_GetTargets(&tl, &tr);

    ch[0] = tl;
    ch[1] = Encoder_GetSpeedL();
    ch[2] = tr;
    ch[3] = Encoder_GetSpeedR();
    ch[4] = WheelSpeed_GetPwmL();
    ch[5] = WheelSpeed_GetPwmR();
    ch[6] = WheelSpeed_GetErrL();
    ch[7] = WheelSpeed_GetErrR();
    ch[8] = WheelSpeed_GetDeltaL();
    ch[9] = WheelSpeed_GetDeltaR();
    ch[10] = Race_GetCmdSpeed();
    ch[11] = Race_GetCmdOmega();
    ch[12] = IMU_GetYawRad();
    ch[13] = (float)Race_GetState();
    ch[14] = Comm_GetVision()->dev;
    ch[15] = (float)Comm_GetVision()->xP_mm;
    ch[16] = (float)Comm_GetVision()->yP_mm;
    ch[17] = Pursuit_GetLast()->kappa;
    ch[18] = Pursuit_GetLast()->v_limit_cm_s;
    ch[19] = IMU_GetTiltDeg();

    Comm_SendJustFloat(ch, DEBUG_STREAM_CHANNELS);
    s_stream_frames++;
}
#endif /* DEBUG_STREAM_ENABLE */

/* ==========================================================================
 * 上电信标
 *
 * 上电发三帧波形 + 一行 ASCII，用来快速区分：
 *   有 ASCII 无波形  → VOFA 的协议/通道数配错
 *   两者都没有       → 接线 / 波特率 / 没烧进去
 *   有波形但不动     → 主循环没跑到发送那步
 * ======================================================================== */
static void control_boot_beacon(void)
{
    float ch[DEBUG_STREAM_CHANNELS];
    uint8_t i;

    for (i = 0; i < DEBUG_STREAM_CHANNELS; i++) {
        ch[i] = 0.0f;
    }
    ch[0] = 1.0f;   /* 第一通道给个 1.0，一眼能看出"帧是新的" */

    /* ASCII 信标：任何串口助手都能看见，不依赖 VOFA 的解析。
     * 顺带标出内环是闭环还是开环，避免"忘了把 WHEEL_LOOP_ENABLE 改回来"。 */
#if (WHEEL_LOOP_ENABLE == 0)
    Comm_SendText("NEUQ-DBG-OK OPENLOOP\r\n");
#else
    Comm_SendText("NEUQ-DBG-OK CLOSEDLOOP\r\n");
#endif

    /* 连发 3 帧，避免 VOFA 打开晚了一步就错过 */
    for (i = 0; i < 3u; i++) {
        Comm_SendJustFloat(ch, DEBUG_STREAM_CHANNELS);
        s_stream_frames++;
    }
}

/* ==========================================================================
 * 对外接口
 * ======================================================================== */
void Control_Init(void)
{
    NEUQ_Debug_init();
    NEUQ_Delay_init();

    Comm_Init();

#if (BOOT_BEACON_ENABLE == 1)
    /* 放在串口初始化之后、其它外设之前：后面任何 Init 卡住都还能看到信标 */
    control_boot_beacon();
#endif

    BoardIO_Init();
    Motor_Init();
    Encoder_Init();

    WheelSpeed_Init();
    Chassis_Init();
    LineFeed_Init();
    Alarm_Init();

    IMU_Init();          /* 没有陀螺也不影响发车，race.c 会退化成轮速差航向 */

    Race_Init();

    BoardIO_Buzzer(80);

    /* 最后开节拍中断：10 ms，100 Hz */
    NEUQ_PIT_init_ms(PIT_CH1, 10);
}

void Control_TickIsr(void)
{
    Encoder_Update(CONTROL_DT_S);   /* 先测速 */

#if (CONTROL_RACE_IN_ISR == 1)
    /* 外环也进中断：Race_Update 严格 100 Hz，不受主循环里串口打印/JSON
     * 之类的阻塞影响。整条链路在同一个节拍里完成：
     *   测速 → 决策/外环(纯追踪) → 内环(轮速) → 下一拍 PWM 生效 */
    Race_Update(CONTROL_DT_S);
    WheelSpeed_Update();            /* 内环用本拍刚下发的新目标 */
#else
    WheelSpeed_Update();            /* 旧行为：外环留在主循环 */
#endif

    s_tick_count++;
    s_tick_flag = 1;
}

uint8_t Control_TakeTick(void)
{
    if (s_tick_flag == 0u) {
        return 0;
    }
    s_tick_flag = 0;
    return 1;
}

uint32_t Control_GetTickCount(void)
{
    return s_tick_count;
}

void Control_Loop(void)
{
    Comm_Poll();        /* 串口解析：视觉帧 / 无线命令 */
    BoardIO_Poll();     /* 按键消抖、蜂鸣器计时、电池采样 */
    IMU_Poll();         /* 陀螺读取 + 航向积分（内部 200 Hz 限速） */
    Alarm_Poll();       /* 故障闪烁与蜂鸣 */
    control_handle_serial();
#if (FEEDBACK_ENABLE == 1)
    control_send_feedback();   /* 50 Hz 回传圈数/里程/航向给图像侧 */
#endif

    if (Control_TakeTick()) {
#if (CONTROL_RACE_IN_ISR == 0)
        Race_Update(CONTROL_DT_S);   /* 旧行为：状态机在主循环推进 */
#endif
        control_health_check();
#if (DEBUG_STREAM_ENABLE == 1)
        control_debug_stream();
#endif
    }
}
