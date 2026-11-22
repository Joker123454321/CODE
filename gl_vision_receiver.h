#ifndef GL_VISION_RECEIVER_H
#define GL_VISION_RECEIVER_H

#include "gl_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Portable STM32 receive state. Feed bytes and query in one execution context,
 * e.g. drain an IRQ/DMA receive buffer in the main loop. */
typedef struct {
    GlWireParser parser;
    GlWireMessage latest;
    uint32_t last_new_frame_ms, timeout_ms;
    bool have_message;
} GlVisionReceiver;

/* timeout_ms must be 1..INT32_MAX, chosen from measured camera latency. */
bool gl_vision_receiver_init(GlVisionReceiver *receiver, uint32_t timeout_ms);
/* True only for a CRC/format-valid NEW frame. Duplicate/old frames do not
 * refresh freshness. After timeout, a different seq can start a new session. */
bool gl_vision_receiver_push(GlVisionReceiver *receiver, uint8_t byte, uint32_t now_ms);
bool gl_vision_receiver_is_fresh(const GlVisionReceiver *receiver, uint32_t now_ms);
/* One complete navigation+obstacle snapshot. Rejects receive timeout, expired
 * known age and saturated age. A fresh blind/stop frame can still be returned. */
bool gl_vision_receiver_get_message(const GlVisionReceiver *receiver, uint32_t now_ms,
    GlWireMessage *message);
/* Returns metres relative to the rear axle; outputs stay unchanged on false.
 * Also rejects expired known capture age and obstacle STOP/BLOCKED requests.
 * Prediction remains path_source=3;
 * the caller decides whether that source is appropriate for its control. */
bool gl_vision_receiver_get_point(const GlVisionReceiver *receiver, uint32_t now_ms,
    float *forward_m, float *left_m);

#ifdef __cplusplus
}
#endif
#endif
