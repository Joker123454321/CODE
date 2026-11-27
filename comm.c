/**
  ******************************************************************************
  * @file    comm.c
  * @brief   串口收发实现
  *
  *          - 中断里只做一件事：把字节塞进接收 FIFO，不在中断里解析；
  *          - 主循环 Comm_Poll() 把视觉字节喂给 gl_vision_receiver 的字节流解析器
  *            （找帧头 + CRC + 滑窗纠错），只有"CRC 通过且 seq 有进展"的新帧
  *            才更新快照；
  *          - 无线口是 ASCII 行协议，逐字节拼行再解析。
  *
  *          接收 FIFO 是单生产（中断）/单消费（主循环），用库的 NEUQ_FIFO。
  ******************************************************************************
  */
#include <stdio.h>
#include <string.h>

#include "NEUQ_lib_include.h"

#include "board_config.h"
#include "comm.h"
#include "gl_feedback_protocol.h"
#include "gl_vision_receiver.h"

/* NEUQ_Uart.c 里有这个实现，但头文件漏了声明，这里补一条 */
extern void NEUQ_Uart_Enable_RX_Interrupt(UART_DEV_ENUM DEV_select, uint8_t priority);

#define COMM_LINE_MAX       64u
#define COMM_JUSTFLOAT_MAX  COMM_JUSTFLOAT_MAX_CH

/* 接收缓冲：直接用库的 NEUQ_FIFO（`NEUQ_lib_include.h` 已经包含了头文件）。
 *
 * 为什么不用自己写的 head/tail 环形缓冲：
 *   1) NEUQ_FIFO 是**双周期索引**实现（索引跑 0..2N-1），`head==tail` 只表示空，
 *      **不会浪费一个槽**，满/空语义清楚；
 *   2) 每次发布索引前后都有 `__DMB()`。自己写的版本没有内存屏障，
 *      -O3 下编译器理论上可以把 `buf[head]=byte` 重排到 `head=next` 之后，
 *      而这段是"中断写 / 主循环读"，一旦重排就会读到旧字节；
 *   3) 库注释写的就是"典型用法为串口中断写入、主循环读取"，正好是本场景。
 *
 * 容量各 256 字节：视觉 29 字节/帧 @50Hz、调试口 ASCII 行，都远远够。
 */
static uint8_t      s_buf_vision[COMM_RX_BUF_SIZE];
static uint8_t      s_buf_debug[COMM_RX_BUF_SIZE];
static NEUQ_FIFO_t  s_fifo_vision;
static NEUQ_FIFO_t  s_fifo_debug;

static char     s_line_debug[COMM_LINE_MAX];
static uint16_t s_line_debug_len;

/* 协议层状态：必须放静态区，别摊在栈上 */
static GlVisionReceiver s_rx;
static VisionFrame      s_vision;

static uint16_t s_fb_seq;
static char     s_tune_key;
static float    s_tune_value;
static uint8_t  s_tune_pending;
static uint32_t s_dbg_bytes;
static uint32_t s_dbg_lines;
static uint8_t  s_motor_pending;
static char     s_motor_key;
static float    s_motor_value;
static char     s_command;

/* --------------------------------------------------------------------------
 * 接收缓冲：一层薄封装，把"满了丢新字节"的策略固定下来
 *
 * NEUQ_FIFO_write_byte 在满时返回 ERROR 并丢弃本字节；比赛数据宁可丢也不能乱序，
 * 所以这里不排队、不阻塞，直接忽略返回值。
 * ------------------------------------------------------------------------ */
static void fifo_put(NEUQ_FIFO_t *fifo, uint8_t byte)
{
    (void)NEUQ_FIFO_write_byte(fifo, byte);
}

static uint8_t fifo_get(NEUQ_FIFO_t *fifo, uint8_t *byte)
{
    return (NEUQ_FIFO_read_byte(fifo, byte) == NEUQ_FIFO_OK) ? 1u : 0u;
}

/* --------------------------------------------------------------------------
 * 二进制帧 → 兼容快照
 *
 * 为什么还要维护 dev / flags 这两个"旧量"：
 *   dev/flags 是由协议字段换算出来的兼容量，控制用的是预瞄点本身。
 * ------------------------------------------------------------------------ */

/* 图像侧是否要求停车。
 * 注意 BLOCKED 的取舍：协议允许把它当停车请求，但它也可能因为"反馈还没到/
 * 几何条件暂时不满足"而瞬时置位；若照单全收，正常跑着的一圈会被一个瞬时
 * 标志停死。所以这里**只在路障处理已激活时才认 BLOCKED**，
 * STOP 与"已激活且限速=0"照常执行。 */
static uint8_t vision_stop_requested(const GlWireMessage *m)
{
    uint8_t active;

    active = ((m->obstacle_flags & GL_OBSTACLE_ACTIVE) != 0u) ? 1u : 0u;

    if ((m->obstacle_flags & GL_OBSTACLE_STOP) != 0u) {
        return 1u;
    }
    if ((active != 0u) && ((m->obstacle_flags & GL_OBSTACLE_BLOCKED) != 0u)) {
        return 1u;
    }
    if ((active != 0u) && (m->obstacle_speed_limit_mmps == 0u)) {
        return 1u;
    }
    return 0u;
}

/* 断路盲区：协议 §4 把 gap_state=2/3/4/6 定义为"已确认断路"。
 * 这里只取 2/3（CROSSING / EXIT_CONFIRM）作为"该进 GAP 状态"的时刻：
 * 4(RECOVERY) 表示已经看到线在恢复，6(PREDICTED) 只是短时预测，
 * 都不该再触发一次盲行。 */
static uint8_t vision_in_gap(const GlWireMessage *m)
{
    if ((m->gap_state == (uint8_t)GL_WIRE_GAP_CROSSING) ||
        (m->gap_state == (uint8_t)GL_WIRE_GAP_EXIT_CONFIRM)) {
        return 1u;
    }
    return 0u;
}

static void vision_take(const GlWireMessage *m, uint32_t now)
{
    uint8_t flags;
    uint8_t stop;
    float   dev;

    /* --- 丢帧统计：正常情况下 seq 只会 +1 --- */
    if ((s_vision.frames != 0u) &&
        ((uint16_t)((uint16_t)m->sequence - s_vision.seq) != 1u)) {
        s_vision.drops++;
    }

    s_vision.seq      = m->sequence;
    s_vision.stamp_ms = now;
    s_vision.frames++;     

    /* --- 导航字段 --- */
    s_vision.xP_mm       = m->xP_mm;
    s_vision.yP_mm       = m->yP_mm;
    s_vision.age_ms      = m->age_ms;
    s_vision.gap_state   = m->gap_state;
    s_vision.path_source = m->path_source;
    s_vision.cross_state = m->cross_state;
    s_vision.circle_state = m->circle_state;

    /* --- 路障字段 --- */
    s_vision.obstacle_color      = m->obstacle_color;
    s_vision.obstacle_state      = m->obstacle_state;
    s_vision.obstacle_flags      = m->obstacle_flags;
    s_vision.obstacle_side       = m->obstacle_side;
    s_vision.obstacle_speed_limit_mmps = m->obstacle_speed_limit_mmps;
    s_vision.obstacle_distance_mm = m->obstacle_distance_mm;
    s_vision.obstacle_stopped_ms  = m->obstacle_stopped_ms;

    stop = vision_stop_requested(m);

    /* --- 旧量 1：归一化偏差（车偏左为正） ---
     * yP 是"赛道中心在车左边多少"：车偏左 ⇒ 中心在右 ⇒ yP<0 ⇒ dev>0。
     * 尺度沿用旧约定：|dev|=100 ≈ 半赛道宽 225 mm。 */
    dev = -((float)m->yP_mm) * (VISION_DEV_MAX / VISION_HALF_TRACK_MM);
    if (dev > VISION_DEV_MAX) {
        dev = VISION_DEV_MAX;
    } else if (dev < -VISION_DEV_MAX) {
        dev = -VISION_DEV_MAX;
    }
    s_vision.dev = dev;

    /* --- 旧量 2：标志位映射 --- */
    flags = 0u;
    if ((m->flags & GL_WIRE_POINT_VALID) != 0u) {
        flags |= VISION_FLAG_VALID;
        if (vision_in_gap(m) == 0u) {
            flags |= VISION_FLAG_LINE;
        }
    }
    if (m->cross_state != (uint8_t)GL_WIRE_CROSS_NONE) {
        flags |= VISION_FLAG_CROSS;
    }
    if (m->circle_state != (uint8_t)GL_WIRE_CIRCLE_NONE) {
        flags |= VISION_FLAG_RING_IN;
        if ((m->circle_state == (uint8_t)GL_WIRE_CIRCLE_LEFT_OUT) ||
            (m->circle_state == (uint8_t)GL_WIRE_CIRCLE_RIGHT_OUT) ||
            (m->circle_state == (uint8_t)GL_WIRE_CIRCLE_LEFT_END) ||
            (m->circle_state == (uint8_t)GL_WIRE_CIRCLE_RIGHT_END)) {
            flags |= VISION_FLAG_RING_OUT;
        }
    }
    if (vision_in_gap(m) != 0u) {
        flags |= VISION_FLAG_GAP;
    }
    if (stop != 0u) {
        flags |= VISION_FLAG_STOP;
    }
    s_vision.flags = flags;

    s_vision.point_valid = (((m->flags & GL_WIRE_POINT_VALID) != 0u) &&
                            ((m->flags & GL_WIRE_UNEXPECTED_LOSS) == 0u) &&
                            (stop == 0u)) ? 1u : 0u;
}

/* --------------------------------------------------------------------------
 * 无线命令解析： P,key,value / S / R
 * ------------------------------------------------------------------------ */
static uint8_t parse_float(const char **pp, float *out)
{
    const char *p;
    float sign;
    float val;
    float frac;
    uint8_t has;

    p    = *pp;
    sign = 1.0f;
    val  = 0.0f;
    frac = 0.1f;
    has  = 0;

    while (*p == ' ') {
        p++;
    }
    if (*p == '-') {
        sign = -1.0f;
        p++;
    } else if (*p == '+') {
        p++;
    }
    while (*p >= '0' && *p <= '9') {
        val = val * 10.0f + (float)(*p - '0');
        p++;
        has = 1;
    }
    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') {
            val += (float)(*p - '0') * frac;
            frac *= 0.1f;
            p++;
            has = 1;
        }
    }
    if (!has) {
        return 0;
    }
    *out = sign * val;
    *pp  = p;
    return 1;
}

static void handle_debug_line(void)
{
    const char *p;
    char key;
    float value;

    p = s_line_debug;

    while (*p == ' ') {
        p++;
    }

    /* W,<key>,<value>：手动调试模式下的左右轮目标 */
    if ((p[0] == 'W' || p[0] == 'w') && (p[1] == ',')) {
        p += 2;
        key = *p;
        if (key == '\0') {
            return;
        }
        p++;
        if (*p == ',') {
            p++;
        }
        if (!parse_float(&p, &value)) {
            return;
        }
        s_motor_key     = key;
        s_motor_value   = value;
        s_motor_pending = 1;
        return;
    }

    /* 单独一个 P（后面没有逗号）：打印帮助，避免"发 P 没反应" */
    if ((p[0] == 'P' || p[0] == 'p') &&
        ((p[1] == '\0') || (p[1] == ' ') || (p[1] == '\r'))) {
        s_command = 'H';
        return;
    }

    if ((p[0] == 'P' || p[0] == 'p') && (p[1] == ',')) {
        p += 2;
        key = *p;
        if (key == '\0') {
            return;
        }
        p++;
        if (*p == ',') {
            p++;
        }
        if (!parse_float(&p, &value)) {
            return;
        }
        s_tune_key     = key;
        s_tune_value   = value;
        s_tune_pending = 1;
        return;
    }

    if ((p[0] == 'S' || p[0] == 's') && (p[1] == '\0' || p[1] == '\r')) {
        s_command = 'S';
        return;
    }
    if ((p[0] == 'R' || p[0] == 'r') && (p[1] == '\0' || p[1] == '\r')) {
        s_command = 'R';
        return;
    }
    if ((p[0] == 'Q' || p[0] == 'q') && (p[1] == '\0' || p[1] == '\r')) {
        s_command = 'Q';
        return;
    }
    if ((p[0] == 'M' || p[0] == 'm') && (p[1] == '\0' || p[1] == '\r')) {
        s_command = 'M';
        return;
    }
    if ((p[0] == 'X' || p[0] == 'x') && (p[1] == '\0' || p[1] == '\r')) {
        s_command = 'X';
        return;
    }
}

/* --------------------------------------------------------------------------
 * 把调试口的字节拼成行：返回 1 表示拼好了一条完整行（已补 '\0'）
 * ------------------------------------------------------------------------ */
static uint8_t poll_debug_line(void)
{
    uint8_t byte;

    while (fifo_get(&s_fifo_debug, &byte)) {
        s_dbg_bytes++;

        /* \r、\n、\r\n 都当作一行结束：不同上位机的"发送新行"设置不一样，
         * 只认 \n 会让"只发 \r"的终端完全没反应。 */
        if ((byte == '\n') || (byte == '\r')) {
            if (s_line_debug_len == 0u) {
                continue;               /* 空行 / CRLF 的第二个字符 */
            }
            s_line_debug[s_line_debug_len] = '\0';
            s_dbg_lines++;
            return 1u;
        }
        if (s_line_debug_len < (uint16_t)(COMM_LINE_MAX - 1u)) {
            s_line_debug[s_line_debug_len] = (char)byte;
            s_line_debug_len++;
        } else {
            s_line_debug_len = 0;   /* 超长行：丢掉重来，防止脏数据把缓冲区搞乱 */
        }
    }
    return 0u;
}

/* ==========================================================================
 * 对外接口
 * ======================================================================== */
void Comm_Init(void)
{
    NEUQ_FIFO_init(&s_fifo_vision, s_buf_vision, COMM_RX_BUF_SIZE);
    NEUQ_FIFO_init(&s_fifo_debug,  s_buf_debug,   COMM_RX_BUF_SIZE);
    s_line_debug_len = 0;
    s_tune_pending   = 0;
    s_motor_pending  = 0;
    s_dbg_bytes      = 0;
    s_dbg_lines      = 0;
    s_command        = 0;
    s_fb_seq         = 0;

    memset(&s_vision, 0, sizeof(s_vision));
    (void)gl_vision_receiver_init(&s_rx, (uint32_t)VISION_TIMEOUT_MS);

    NEUQ_Uart_init(COMM_VISION_UART, COMM_VISION_BAUD);
    NEUQ_Uart_init(COMM_DEBUG_UART,  COMM_DEBUG_BAUD);

    NEUQ_Uart_Enable_RX_Interrupt(COMM_VISION_UART, 2);
    NEUQ_Uart_Enable_RX_Interrupt(COMM_DEBUG_UART,  3);
}

void Comm_OnByteVision(uint8_t byte)
{
    fifo_put(&s_fifo_vision, byte);
}

void Comm_OnByteDebug(uint8_t byte)
{
    fifo_put(&s_fifo_debug, byte);
}

void Comm_Poll(void)
{
    uint8_t  byte;
    uint32_t now;

    now = HAL_GetTick();

    /* 视觉口：字节直接进协议解析器，凑够一帧且 CRC/seq 通过才更新快照 */
    while (fifo_get(&s_fifo_vision, &byte)) {
        if (gl_vision_receiver_push(&s_rx, byte, now)) {
            vision_take(&s_rx.latest, now);
        }
    }

    /* 调试口：仍然是 ASCII 行 */
    while (poll_debug_line()) {
        handle_debug_line();
        s_line_debug_len = 0;
    }
}

uint8_t Comm_VisionIsFresh(uint32_t now_ms)
{
    GlWireMessage probe;

    /* get_message 同时检查：接收超时、age_ms 过期、age_ms 饱和（FFFE） */
    return gl_vision_receiver_get_message(&s_rx, now_ms, &probe) ? 1u : 0u;
}

uint32_t Comm_VisionAgeMs(uint32_t now_ms)
{
    uint32_t age;

    if (!s_rx.have_message) {
        return 0xFFFFFFFFu;
    }
    age = now_ms - s_rx.last_new_frame_ms;
    if ((s_rx.latest.age_ms != GL_WIRE_AGE_UNKNOWN) &&
        (s_rx.latest.age_ms != GL_WIRE_AGE_SATURATED)) {
        age += (uint32_t)s_rx.latest.age_ms;
    }
    return age;
}

const VisionFrame *Comm_GetVision(void)
{
    return &s_vision;
}

uint8_t Comm_GetPoint(float *forward_m, float *left_m)
{
    if ((forward_m == 0) || (left_m == 0)) {
        return 0u;
    }
    if (Comm_VisionIsFresh(HAL_GetTick()) == 0u) {
        return 0u;
    }
    if (s_vision.point_valid == 0u) {
        return 0u;
    }
    *forward_m = (float)s_vision.xP_mm / 1000.0f;
    *left_m    = (float)s_vision.yP_mm / 1000.0f;
    return 1u;
}

void Comm_SendFeedback(uint8_t lap, int32_t distance_mm, float yaw_rad, float speed_cm_s)
{
    GlFeedbackMessage m;
    uint8_t bytes[GL_FEEDBACK_WIRE_SIZE];
    float   mmps;

    memset(&m, 0, sizeof(m));
    m.sequence = s_fb_seq;
    s_fb_seq   = (uint16_t)(s_fb_seq + 1u);

    m.flags = 0x01u;                     /* bit0：运动量有效 */
    if (lap > 0u) {
        m.lap   = (uint16_t)lap;
        m.flags |= 0x02u;                /* bit1：圈数有效 */
    }
    m.distance_mm = distance_mm;

    /* 航向：板上 IMU 的 yaw 已是左转为正，与协议一致，只换单位 */
    m.yaw_mrad = (int32_t)(yaw_rad * 1000.0f);

    /* 车速：cm/s → mm/s，int16 饱和，避免高速时回绕成负值 */
    mmps = speed_cm_s * 10.0f;
    if (mmps > 32000.0f) {
        mmps = 32000.0f;
    } else if (mmps < -32000.0f) {
        mmps = -32000.0f;
    }
    m.speed_mmps = (int16_t)mmps;

    /* 采样后立即编码发送，所以年龄恒为 0（香橙派侧 >200 ms 会丢弃反馈） */
    m.sample_age_ms = 0u;

    if (gl_feedback_encode(&m, bytes)) {
        NEUQ_Uart_write_data(COMM_VISION_UART, bytes, GL_FEEDBACK_WIRE_SIZE);
    }
}

void Comm_SendText(const char *text)
{
    if (text == 0) {
        return;
    }
    NEUQ_Uart_write_string(COMM_DEBUG_UART, (uint8_t *)text);
}

void Comm_SendJustFloat(const float *ch, uint8_t count)
{
    uint8_t buf[COMM_JUSTFLOAT_MAX * 4u + 4u];
    uint8_t i;
    uint32_t bits;

    if (ch == 0) {
        return;
    }
    if (count > COMM_JUSTFLOAT_MAX) {
        count = COMM_JUSTFLOAT_MAX;
    }

    for (i = 0; i < count; i++) {
        memcpy(&bits, &ch[i], 4);
        buf[i * 4u + 0u] = (uint8_t)(bits & 0xFFu);
        buf[i * 4u + 1u] = (uint8_t)((bits >> 8) & 0xFFu);
        buf[i * 4u + 2u] = (uint8_t)((bits >> 16) & 0xFFu);
        buf[i * 4u + 3u] = (uint8_t)((bits >> 24) & 0xFFu);
    }
    buf[count * 4u] = 0x00u;
    buf[count * 4u + 1u] = 0x00u;
    buf[count * 4u + 2u] = 0x80u;
    buf[count * 4u + 3u] = 0x7Fu;

    NEUQ_Uart_write_data(COMM_DEBUG_UART, buf, (uint32_t)(count * 4u + 4u));
}

uint8_t Comm_TakeTune(char *key, float *value)
{
    if (!s_tune_pending) {
        return 0;
    }
    if (key != 0) {
        *key = s_tune_key;
    }
    if (value != 0) {
        *value = s_tune_value;
    }
    s_tune_pending = 0;
    return 1;
}

uint8_t Comm_TakeMotor(char *key, float *value)
{
    if (!s_motor_pending) {
        return 0;
    }
    if (key != 0) {
        *key = s_motor_key;
    }
    if (value != 0) {
        *value = s_motor_value;
    }
    s_motor_pending = 0;
    return 1;
}

void Comm_GetDebugStats(uint32_t *rx_bytes, uint32_t *lines)
{
    if (rx_bytes != 0) {
        *rx_bytes = s_dbg_bytes;
    }
    if (lines != 0) {
        *lines = s_dbg_lines;
    }
}

char Comm_TakeCommand(void)
{
    char cmd;

    cmd = s_command;
    s_command = 0;
    return cmd;
}
