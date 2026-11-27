/**
  ******************************************************************************
  * @file    comm.h
  * @brief   串口收发：视觉帧（UART4，二进制 29 字节）+ 无线调试（USART1，ASCII）
  *
  * ============================ 视觉协议（给图像组） ============================
  *  物理层：UART4，PC10=STM32 TX，PC11=STM32 RX，115200 8N1，共地。
  *
  *  帧格式以 comm/PROTOCOL.md 为准，协议实现直接复用 comm/ 目录下的文件，
  *  本工程不复制、不改写协议层：
  *
  *      AA 55 | TYPE=01 | LEN=17 | seq(2) | gap(1) path(1) cross(1) circle(1)
  *      | flags(1) | xP_mm(2) | yP_mm(2)
  *      | obs_color(1) obs_state(1) obs_flags(1) obs_side(1)
  *      | obs_speed_limit(2) obs_distance(2) obs_stopped(2)
  *      | age_ms(2) | CRC16(2)                          —— 整帧 29 字节
  *
  *      comm/gl_protocol.h/.c          帧编解码 + CRC16/CCITT-FALSE + 字节流解析
  *      comm/gl_vision_receiver.h/.c   新鲜度（接收超时 + age_ms）+ seq 去重
  *      comm/gl_feedback_protocol.h/.c 反向 TYPE=03 运动/圈数回传（24 字节）
  *
  *  坐标约定：
  *    - xP_mm / yP_mm 是"后轴中点 → 预瞄点"的前向/左向距离，单位 mm；
  *    - 左为正，所以"车偏左"时赛道中心在车的右侧 ⇒ yP_mm < 0；
  *    - 旧外环要的 dev（车偏左为正，-100~+100）由 yP 换算：
  *          dev = -yP_mm × 100 / 225      （225 mm = 45 cm 赛道的半宽）
  *      控制本身用预瞄点，dev 只作调试与兼容。
  *
  * ============================ 反向反馈（TYPE=03） ============================
  *  (圈数, 里程, 航向, 车速) 回传给香橙派，圈数只有主板知道：
  *
  *      AA 55 | TYPE=03 | LEN=12 | seq(2) | lap(2) | flags(1) | 0(1)
  *      | distance_mm(4) | yaw_mrad(4) | speed_mmps(2) | sample_age_ms(2)
  *      | CRC16(2)                                       —— 整帧 24 字节
  *
  *  flags: bit0 运动量有效、bit1 圈数有效（lap==0 时 bit1 必须为 0）。
  *  香橙派侧（comm/vision_serial.cpp）会丢弃 sample_age_ms > 200 的反馈，
  *  所以本端 sample_age_ms 恒填 0（采样后立即发送）。
  *
  * ============================ 无线调试协议（可选） ============================
  *  USART1，115200 8N1，ASCII 行。用于现场调参、看状态，不影响比赛流程。
  *
  *      P,<key>,<value>\n   调参：key 为单字符，value 为浮点
  *      W,<key>,<value>\n   手动电机目标（cm/s）：l 左轮 / r 右轮 / b 双轮
  *      S\n                 回传一行文本状态
  *      Q\n                 回传当前调参值
  *      M\n / X\n           进入 / 退出手动调试模式
  *      R\n                 复位到"等待发车"
  *
  *  P 的 key（control.c 里实现）：
  *      'v' 基础车速       'k' 内环 Kp        'u' 内环 Ki
  *      'l' 侧向加速度上限  'y' 角速度环 Kp     'z' 角速度环 Ki
  *      'p'/'i'/'d' 偏差外环 Kp/Ki/Kd 倍数
  ******************************************************************************
  */
#ifndef _COMM_H_
#define _COMM_H_

#include <stdint.h>

/*------------------------------------------------------------------------------
 * 兼容位：race.c / line_follow.c 仍然按这套标志工作。
 * 这些位不改动 race.c 的判据，由 comm.c 从二进制帧的
 * gap_state / cross_state / circle_state / obstacle_flags 映射得到。
 *---------------------------------------------------------------------------*/
#define VISION_FLAG_VALID       0x01u   /* P 点有效（gl flags bit0） */
#define VISION_FLAG_CROSS       0x02u   /* cross_state != NONE */
#define VISION_FLAG_RING_IN     0x04u   /* circle_state != NONE */
#define VISION_FLAG_RING_OUT    0x08u   /* circle_state ∈ {OUT, END} */
#define VISION_FLAG_GAP         0x10u   /* gap_state ∈ {CROSSING, EXIT_CONFIRM} */
#define VISION_FLAG_LINE        0x20u   /* 正常赛道可信（有 P 点且不在断路盲区） */
#define VISION_FLAG_STOP        0x40u   /* 图像侧要求停车（STOP/BLOCKED） */

/** 最近一帧的完整快照。字段名与 comm/PROTOCOL.md 一一对应，便于对拍。 */
typedef struct
{
    /* --- 兼容旧接口的两个量 --- */
    float    dev;        /* 由 yP_mm 换算的归一化偏差，正 = 车偏左（右打舵） */
    uint8_t  flags;      /* VISION_FLAG_*，由下面各状态映射得到 */

    /* --- 接收统计 --- */
    uint16_t seq;        /* 协议序号（16 位） */
    uint32_t stamp_ms;   /* 收到该帧的本地时刻 HAL_GetTick() */
    uint32_t frames;     /* 累计接受的新帧数 */
    uint32_t drops;      /* 序号不连续次数 */

    /* --- 导航 --- */
    int16_t  xP_mm;      /* 后轴中点到预瞄点：前向，mm */
    int16_t  yP_mm;      /* 后轴中点到预瞄点：左向，mm */
    uint16_t age_ms;     /* 相机帧开始 → 串口首字节写出，FFFF 未知 */
    uint8_t  point_valid;/* 本帧 P 点可用（已剔除 STOP/BLOCKED） */
    uint8_t  gap_state;  /* GlWireGap */
    uint8_t  path_source;/* GlWirePath */
    uint8_t  cross_state;/* GlWireCross */
    uint8_t  circle_state;/* GlWireCircle */

    /* --- 路障字段 --- */
    uint8_t  obstacle_color;      /* 0 无 / 1 绿 / 2 黄 / 3 红 */
    uint8_t  obstacle_state;      /* GlWireObstacleState */
    uint8_t  obstacle_flags;      /* GL_OBSTACLE_* */
    int8_t   obstacle_side;       /* +1 左 / -1 右 / 0 未选 */
    uint16_t obstacle_speed_limit_mmps; /* FFFF = 本模块不限速，0 = 停车 */
    int16_t  obstacle_distance_mm;      /* 后轴 → 障碍前向距离，调试用 */
    uint16_t obstacle_stopped_ms;       /* 已确认停稳累计时间，0~5000 */
} VisionFrame;

/** 初始化两个串口、接收中断与协议解析器 */
void Comm_Init(void);

/** 串口中断里调用（NEUQ_Interrupts.c 的两个回调） */
void Comm_OnByteVision(uint8_t byte);
void Comm_OnByteDebug(uint8_t byte);

/** 主循环解析（非阻塞，每次把缓冲区里的字节处理完） */
void Comm_Poll(void);

/** 视觉帧是否可用：既要"最近有收到"，也要 age_ms 没有过期 */
uint8_t Comm_VisionIsFresh(uint32_t now_ms);
/** 总年龄 = 本地接收间隔 + 帧自身 age_ms；0xFFFFFFFF 表示从未收到 */
uint32_t Comm_VisionAgeMs(uint32_t now_ms);
/** 取最近一帧快照（指针常驻，不拷贝） */
const VisionFrame *Comm_GetVision(void);

/** 取预瞄点（米，后轴坐标，前/左为正），不可用时返回 0 且不改输出。
  * **故意不经过 gl_vision_receiver_get_point**：那条路径把 BLOCKED 一律当停车，
  * 而本端在"路障处理未激活"时不允许一个瞬时 BLOCKED 把车停死（见 comm.c）。 */
uint8_t Comm_GetPoint(float *forward_m, float *left_m);

/** 反向 TYPE=03 反馈。lap=0 表示"还没发车"，此时不置圈数有效位。
  * yaw_rad 左转为正，speed_cm_s 前进为正。 */
void Comm_SendFeedback(uint8_t lap, int32_t distance_mm, float yaw_rad, float speed_cm_s);

/** 向无线口发一行文本（microlib 下不支持 %f，只用 %d/%s） */
void Comm_SendText(const char *text);
/** 向无线口发 VOFA+ JustFloat 帧（ch 为浮点数组，尾部自动加 0x00 0x00 0x80 0x7f） */
void Comm_SendJustFloat(const float *ch, uint8_t count);

/** 取一条待处理的调参命令（返回 1 表示取到） */
uint8_t Comm_TakeTune(char *key, float *value);
/** 取一条手动电机命令（W,<key>,<value>），返回 1 表示取到 */
uint8_t Comm_TakeMotor(char *key, float *value);
/** 取一条待处理的命令（S/Q/M/X/R/H），返回 0 表示没有 */
char Comm_TakeCommand(void);

/** 调试口接收统计：累计字节数与已解析行数（排查"指令没反应"） */
void Comm_GetDebugStats(uint32_t *rx_bytes, uint32_t *lines);

#endif /* _COMM_H_ */
