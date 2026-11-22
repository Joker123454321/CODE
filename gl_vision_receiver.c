#include "gl_vision_receiver.h"
#include <string.h>

bool gl_vision_receiver_init(GlVisionReceiver *receiver, uint32_t timeout_ms)
{
    if (!receiver || timeout_ms == 0 || timeout_ms > INT32_MAX) return false;
    memset(receiver, 0, sizeof(*receiver));
    gl_wire_parser_init(&receiver->parser);
    receiver->timeout_ms = timeout_ms;
    return true;
}

bool gl_vision_receiver_is_fresh(const GlVisionReceiver *receiver, uint32_t now_ms)
{
    return receiver && receiver->have_message &&
        (uint32_t)(now_ms - receiver->last_new_frame_ms) < receiver->timeout_ms;
}

bool gl_vision_receiver_push(GlVisionReceiver *receiver, uint8_t byte, uint32_t now_ms)
{
    GlWireMessage next;
    if (!receiver || receiver->timeout_ms == 0 ||
        !gl_wire_parser_push(&receiver->parser, byte, &next)) return false;
    if (receiver->have_message) {
        const uint16_t delta = (uint16_t)(next.sequence - receiver->latest.sequence);
        if (delta == 0) return false;
        /* Normal wrap 65535 -> 0 is delta=1. Reject backwards progress while
         * connected, but allow an Orange Pi restart after the receive timeout. */
        if (delta >= 0x8000u && gl_vision_receiver_is_fresh(receiver, now_ms)) return false;
    }
    receiver->latest = next;
    receiver->last_new_frame_ms = now_ms;
    receiver->have_message = true;
    return true;
}

bool gl_vision_receiver_get_message(const GlVisionReceiver *receiver, uint32_t now_ms,
    GlWireMessage *message)
{
    if (!message || !gl_vision_receiver_is_fresh(receiver, now_ms)) return false;
    if (receiver->latest.age_ms != GL_WIRE_AGE_UNKNOWN) {
        if (receiver->latest.age_ms == GL_WIRE_AGE_SATURATED) return false;
        const uint32_t elapsed = (uint32_t)(now_ms - receiver->last_new_frame_ms);
        if ((uint32_t)receiver->latest.age_ms + elapsed >= receiver->timeout_ms) return false;
    }
    *message = receiver->latest;
    return true;
}

bool gl_vision_receiver_get_point(const GlVisionReceiver *receiver, uint32_t now_ms,
    float *forward_m, float *left_m)
{
    GlWireMessage message;
    if (!forward_m || !left_m ||
        !gl_vision_receiver_get_message(receiver, now_ms, &message) ||
        !(message.flags & GL_WIRE_POINT_VALID) ||
        (message.obstacle_flags & (GL_OBSTACLE_STOP | GL_OBSTACLE_BLOCKED))) return false;
    *forward_m = message.xP_mm / 1000.0f;
    *left_m = message.yP_mm / 1000.0f;
    return true;
}
