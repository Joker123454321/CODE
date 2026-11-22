#ifndef GL_FEEDBACK_PROTOCOL_H
#define GL_FEEDBACK_PROTOCOL_H

#include "gl_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Unchanged vehicle-to-vision TYPE=03 feedback: AA55 TYPE LEN payload CRC.
 * LEN=0x12 (18), total 24 bytes, LE; CRC covers offsets 2 through 21. */
#define GL_FEEDBACK_TYPE 0x03u
#define GL_FEEDBACK_PAYLOAD_SIZE 18u
#define GL_FEEDBACK_WIRE_SIZE 24u

typedef struct {
    uint16_t sequence, lap;
    uint8_t flags; /* bit0 motion valid; bit1 lap valid. Other bits must be zero. */
    int32_t distance_mm, yaw_mrad;
    int16_t speed_mmps;
    uint16_t sample_age_ms; /* Sampling to send; ffff is unknown, rejected by receiver. */
} GlFeedbackMessage;

/* Zero-initialize before first use. */
typedef struct {
    uint8_t bytes[GL_FEEDBACK_WIRE_SIZE];
    uint8_t count;
} GlFeedbackParser;

bool gl_feedback_encode(const GlFeedbackMessage *message,
    uint8_t bytes[GL_FEEDBACK_WIRE_SIZE]);
/* CRC/format failure leaves *message unchanged. */
bool gl_feedback_decode(const uint8_t bytes[GL_FEEDBACK_WIRE_SIZE],
    GlFeedbackMessage *message);
bool gl_feedback_parser_push(GlFeedbackParser *parser, uint8_t byte,
    GlFeedbackMessage *message);

#ifdef __cplusplus
}
#endif
#endif
