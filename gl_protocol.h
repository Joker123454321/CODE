#ifndef GL_PROTOCOL_H
#define GL_PROTOCOL_H

/* Portable C99 wire protocol. STM32 only needs this header and gl_protocol.c. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GL_WIRE_TYPE 0x01u
#define GL_WIRE_PAYLOAD_SIZE 23u
#define GL_WIRE_SIZE 29u
#define GL_WIRE_AGE_UNKNOWN UINT16_MAX
#define GL_WIRE_AGE_SATURATED (UINT16_MAX - 1u)
#define GL_WIRE_PROFILE "points-and-actual-states/3"

enum {
    GL_WIRE_POINT_VALID = 1u << 0,
    GL_WIRE_UNEXPECTED_LOSS = 1u << 1
};

enum {
    GL_OBSTACLE_ACTIVE = 1u << 0,
    GL_OBSTACLE_STOP = 1u << 1,
    GL_OBSTACLE_SLOW = 1u << 2,
    GL_OBSTACLE_OVERRIDE = 1u << 3,
    GL_OBSTACLE_BLOCKED = 1u << 4,
    GL_OBSTACLE_FEEDBACK = 1u << 5,
    GL_OBSTACLE_CONFIRMED = 1u << 6
};

/* Explicit protocol values, independent of compiler enum size and struct layout. */
typedef enum {
    GL_WIRE_GAP_NORMAL, GL_WIRE_GAP_SUSPECT, GL_WIRE_GAP_CROSSING,
    GL_WIRE_GAP_EXIT_CONFIRM, GL_WIRE_GAP_RECOVERY,
    GL_WIRE_GAP_APPROACH, GL_WIRE_GAP_PREDICTED
} GlWireGap;
typedef enum {
    GL_WIRE_PATH_NONE, GL_WIRE_PATH_LOWER, GL_WIRE_PATH_TOP_EXIT, GL_WIRE_PATH_PREDICTED
} GlWirePath;
typedef enum { GL_WIRE_CROSS_NONE, GL_WIRE_CROSS_BEGIN, GL_WIRE_CROSS_IN } GlWireCross;
typedef enum {
    GL_WIRE_CIRCLE_NONE,
    GL_WIRE_CIRCLE_LEFT_BEGIN, GL_WIRE_CIRCLE_RIGHT_BEGIN,
    GL_WIRE_CIRCLE_LEFT_IN, GL_WIRE_CIRCLE_RIGHT_IN,
    GL_WIRE_CIRCLE_LEFT_RUNNING, GL_WIRE_CIRCLE_RIGHT_RUNNING,
    GL_WIRE_CIRCLE_LEFT_OUT, GL_WIRE_CIRCLE_RIGHT_OUT,
    GL_WIRE_CIRCLE_LEFT_END, GL_WIRE_CIRCLE_RIGHT_END
} GlWireCircle;

typedef enum {
    GL_WIRE_OBSTACLE_NONE = 0,
    GL_WIRE_OBSTACLE_GREEN = 1,
    GL_WIRE_OBSTACLE_YELLOW = 2,
    GL_WIRE_OBSTACLE_RED = 3
} GlWireObstacleColor;
typedef enum {
    GL_WIRE_OBSTACLE_NORMAL = 0,
    GL_WIRE_OBSTACLE_CONFIRM = 1,
    GL_WIRE_OBSTACLE_PASS = 2,
    GL_WIRE_OBSTACLE_APPROACH = 3,
    GL_WIRE_OBSTACLE_OFFSET = 4,
    GL_WIRE_OBSTACLE_BYPASS = 5,
    GL_WIRE_OBSTACLE_RETURN = 6,
    GL_WIRE_OBSTACLE_RED_BRAKE = 7,
    GL_WIRE_OBSTACLE_RED_WAIT = 8,
    GL_WIRE_OBSTACLE_RELEASE = 9
} GlWireObstacleState;

typedef struct {
    uint16_t sequence;
    uint8_t gap_state, path_source, cross_state, circle_state;
    uint8_t flags; /* bit0: P valid; bit1: unexpected loss. Other bits must be zero. */
    int16_t xP_mm, yP_mm; /* Rear-axle midpoint; forward/left positive. */
    uint8_t obstacle_color, obstacle_state, obstacle_flags;
    int8_t obstacle_side; /* +1 left, -1 right, 0 not selected. */
    uint16_t obstacle_speed_limit_mmps; /* ffff: no obstacle speed restriction. */
    int16_t obstacle_distance_mm; /* Rear axle to obstacle, forward positive. */
    uint16_t obstacle_stopped_ms; /* Confirmed standstill duration, 0..5000. */
    uint16_t age_ms; /* Driver-reported frame-start to send; ffff unknown, fffe too old. */
} GlWireMessage;

/* AA 55 | TYPE=01 | LEN=17(hex) | seq(2) | gap/path/cross/circle(4) |
 * flags(1) | xP(2) | yP(2) | obstacle_color/state/flags/side(4) |
 * obstacle_speed_limit(2) | obstacle_distance(2) | obstacle_stopped(2) |
 * age_ms(2) | CRC16(2). The 29-byte frame includes navigation and obstacle
 * status for the same image. CRC covers byte offsets 2 through 26 inclusive.
 * This profile differs from the original PDF and former 19-byte navigation.
 * Encode fields explicitly; never transmit sizeof(GlWireMessage). */
/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xffff, no reflection/xorout. */
uint16_t gl_wire_crc16(const uint8_t *bytes, size_t count);
bool gl_wire_encode(const GlWireMessage *message, uint8_t bytes[GL_WIRE_SIZE]);
/* CRC/format failure leaves *message unchanged. Multi-byte wire values are LE. */
bool gl_wire_decode(const uint8_t bytes[GL_WIRE_SIZE], GlWireMessage *message);

typedef struct {
    uint8_t bytes[GL_WIRE_SIZE];
    uint8_t count;
} GlWireParser;

void gl_wire_parser_init(GlWireParser *parser);
/* Feed bytes in arrival order. True only when a complete valid packet arrives. */
bool gl_wire_parser_push(GlWireParser *parser, uint8_t byte, GlWireMessage *message);

#ifdef __cplusplus
}
#endif
#endif
