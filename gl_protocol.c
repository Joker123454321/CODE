#include "gl_protocol.h"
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

uint16_t gl_wire_crc16(const uint8_t *bytes, size_t count)
{
    uint16_t crc = 0xffffu;
    for (size_t i = 0; i < count; ++i) {
        crc ^= (uint16_t)((uint16_t)bytes[i] << 8);
        for (int bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc & 0x8000u)
                ? ((uint32_t)crc << 1) ^ 0x1021u : (uint32_t)crc << 1);
    }
    return crc;
}

static bool valid_message(const GlWireMessage *m)
{
    const uint8_t known_flags = GL_WIRE_POINT_VALID | GL_WIRE_UNEXPECTED_LOSS;
    if ((m->flags & (uint8_t)~known_flags) || m->gap_state > GL_WIRE_GAP_PREDICTED ||
        m->path_source > GL_WIRE_PATH_PREDICTED || m->cross_state > GL_WIRE_CROSS_IN ||
        m->circle_state > GL_WIRE_CIRCLE_RIGHT_END) return false;
    if (m->obstacle_color > GL_WIRE_OBSTACLE_RED ||
        m->obstacle_state > GL_WIRE_OBSTACLE_RELEASE || (m->obstacle_flags & 0x80u) ||
        m->obstacle_side < -1 || m->obstacle_side > 1 || m->obstacle_stopped_ms > 5000u ||
        ((m->obstacle_flags & GL_OBSTACLE_STOP) && m->obstacle_speed_limit_mmps != 0))
        return false;
    if (m->flags & GL_WIRE_POINT_VALID)
        return !(m->flags & GL_WIRE_UNEXPECTED_LOSS) &&
            m->path_source != GL_WIRE_PATH_NONE && m->xP_mm > 0;
    /* Invalid coordinates are zero, not a straight-ahead command. */
    return m->xP_mm == 0 && m->yP_mm == 0;
}

bool gl_wire_encode(const GlWireMessage *m, uint8_t bytes[GL_WIRE_SIZE])
{
    if (!m || !bytes || !valid_message(m)) return false;
    bytes[0] = 0xaa;
    bytes[1] = 0x55;
    bytes[2] = GL_WIRE_TYPE;
    bytes[3] = GL_WIRE_PAYLOAD_SIZE;
    put16(bytes + 4, m->sequence);
    bytes[6] = m->gap_state;
    bytes[7] = m->path_source;
    bytes[8] = m->cross_state;
    bytes[9] = m->circle_state;
    bytes[10] = m->flags;
    put16(bytes + 11, (uint16_t)m->xP_mm);
    put16(bytes + 13, (uint16_t)m->yP_mm);
    bytes[15] = m->obstacle_color;
    bytes[16] = m->obstacle_state;
    bytes[17] = m->obstacle_flags;
    bytes[18] = (uint8_t)m->obstacle_side;
    put16(bytes + 19, m->obstacle_speed_limit_mmps);
    put16(bytes + 21, (uint16_t)m->obstacle_distance_mm);
    put16(bytes + 23, m->obstacle_stopped_ms);
    put16(bytes + 25, m->age_ms);
    put16(bytes + 27, gl_wire_crc16(bytes + 2, 25));
    return true;
}

bool gl_wire_decode(const uint8_t bytes[GL_WIRE_SIZE], GlWireMessage *m)
{
    GlWireMessage next;
    if (!bytes || !m || bytes[0] != 0xaa || bytes[1] != 0x55 ||
        bytes[2] != GL_WIRE_TYPE || bytes[3] != GL_WIRE_PAYLOAD_SIZE ||
        get16(bytes + 27) != gl_wire_crc16(bytes + 2, 25)) return false;
    memset(&next, 0, sizeof(next));
    next.sequence = get16(bytes + 4);
    next.gap_state = bytes[6];
    next.path_source = bytes[7];
    next.cross_state = bytes[8];
    next.circle_state = bytes[9];
    next.flags = bytes[10];
    next.xP_mm = get_signed16(bytes + 11);
    next.yP_mm = get_signed16(bytes + 13);
    next.obstacle_color = bytes[15];
    next.obstacle_state = bytes[16];
    next.obstacle_flags = bytes[17];
    next.obstacle_side = (int8_t)(bytes[18] < 0x80u ? (int)bytes[18] : (int)bytes[18] - 256);
    next.obstacle_speed_limit_mmps = get16(bytes + 19);
    next.obstacle_distance_mm = get_signed16(bytes + 21);
    next.obstacle_stopped_ms = get16(bytes + 23);
    next.age_ms = get16(bytes + 25);
    if (!valid_message(&next)) return false;
    *m = next;
    return true;
}

void gl_wire_parser_init(GlWireParser *parser)
{
    if (parser) parser->count = 0;
}

bool gl_wire_parser_push(GlWireParser *parser, uint8_t byte, GlWireMessage *m)
{
    if (!parser || !m) return false;
    parser->bytes[parser->count++] = byte;
    if (parser->count < GL_WIRE_SIZE) return false;
    if (gl_wire_decode(parser->bytes, m)) {
        parser->count = 0;
        return true;
    }
    /* A one-byte sliding window recovers after noise, a dropped/inserted byte,
     * or a false header inside payload. Never change the last accepted result. */
    memmove(parser->bytes, parser->bytes + 1, GL_WIRE_SIZE - 1);
    parser->count = GL_WIRE_SIZE - 1;
    return false;
}
