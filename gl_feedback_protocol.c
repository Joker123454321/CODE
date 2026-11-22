#include "gl_feedback_protocol.h"
#include <string.h>

static void put16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t get_signed16(const uint8_t *p)
{
    const uint16_t value = get16(p);
    return (int16_t)(value < 0x8000u ? (int32_t)value : (int32_t)value - 65536);
}

static void put32(uint8_t *p, int32_t value)
{
    const uint32_t encoded = (uint32_t)value;
    for (int i = 0; i < 4; ++i) p[i] = (uint8_t)(encoded >> (i * 8));
}

static int32_t get_signed32(const uint8_t *p)
{
    uint32_t value = 0;
    for (int i = 0; i < 4; ++i) value |= (uint32_t)p[i] << (i * 8);
    return value <= INT32_MAX ? (int32_t)value :
        (int32_t)((int64_t)value - INT64_C(4294967296));
}

bool gl_feedback_encode(const GlFeedbackMessage *m, uint8_t bytes[GL_FEEDBACK_WIRE_SIZE])
{
    if (!m || !bytes || (m->flags & ~3u) || ((m->flags & 2u) && m->lap == 0))
        return false;
    bytes[0] = 0xaa;
    bytes[1] = 0x55;
    bytes[2] = GL_FEEDBACK_TYPE;
    bytes[3] = GL_FEEDBACK_PAYLOAD_SIZE;
    put16(bytes + 4, m->sequence);
    put16(bytes + 6, m->lap);
    bytes[8] = m->flags;
    bytes[9] = 0;
    put32(bytes + 10, m->distance_mm);
    put32(bytes + 14, m->yaw_mrad);
    put16(bytes + 18, (uint16_t)m->speed_mmps);
    put16(bytes + 20, m->sample_age_ms);
    put16(bytes + 22, gl_wire_crc16(bytes + 2, 20));
    return true;
}

bool gl_feedback_decode(const uint8_t bytes[GL_FEEDBACK_WIRE_SIZE], GlFeedbackMessage *m)
{
    GlFeedbackMessage next;
    if (!bytes || !m || bytes[0] != 0xaa || bytes[1] != 0x55 ||
        bytes[2] != GL_FEEDBACK_TYPE || bytes[3] != GL_FEEDBACK_PAYLOAD_SIZE ||
        get16(bytes + 22) != gl_wire_crc16(bytes + 2, 20) || bytes[9] ||
        (bytes[8] & ~3u)) return false;
    memset(&next, 0, sizeof(next));
    next.sequence = get16(bytes + 4);
    next.lap = get16(bytes + 6);
    next.flags = bytes[8];
    next.distance_mm = get_signed32(bytes + 10);
    next.yaw_mrad = get_signed32(bytes + 14);
    next.speed_mmps = get_signed16(bytes + 18);
    next.sample_age_ms = get16(bytes + 20);
    if ((next.flags & 2u) && next.lap == 0) return false;
    *m = next;
    return true;
}

bool gl_feedback_parser_push(GlFeedbackParser *parser, uint8_t byte, GlFeedbackMessage *m)
{
    if (!parser || !m) return false;
    parser->bytes[parser->count++] = byte;
    if (parser->count < GL_FEEDBACK_WIRE_SIZE) return false;
    if (gl_feedback_decode(parser->bytes, m)) {
        parser->count = 0;
        return true;
    }
    memmove(parser->bytes, parser->bytes + 1, GL_FEEDBACK_WIRE_SIZE - 1);
    parser->count = GL_FEEDBACK_WIRE_SIZE - 1;
    return false;
}
