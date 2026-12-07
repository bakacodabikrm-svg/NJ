#include "motor_can.h"
#include <string.h>

static bool valid_id(uint8_t id) { return id >= 1U && id <= 4U; }
static bool begin(mc_frame_t *out, uint8_t id, uint8_t op, uint8_t len)
{
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    if (!valid_id(id)) return false;
    out->id = (uint32_t)id << 8;
    out->dlc = len;
    out->data[0] = op;
    out->data[len-1U] = 0x6B;
    return true;
}
static uint16_t be16(const uint8_t *p)
{ return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }
bool mc_velocity_x(mc_frame_t *out, uint8_t id, int32_t raw,
                   uint16_t accel, bool sync)
{
    uint32_t mag;
    if (out) memset(out, 0, sizeof(*out));
    if (raw < -30000 || raw > 30000) return false;
    if (!begin(out, id, 0xF6, 8)) return false;
    mag = (uint32_t)(raw < 0 ? -raw : raw);
    out->data[1] = raw < 0 ? 1U : 0U;
    out->data[2] = (uint8_t)(accel >> 8);
    out->data[3] = (uint8_t)accel;
    out->data[4] = (uint8_t)(mag >> 8);
    out->data[5] = (uint8_t)mag;
    out->data[6] = sync ? 1U : 0U;
    return true;
}
bool mc_enable(mc_frame_t *out, uint8_t id, bool enabled, bool sync)
{
    if (!begin(out, id, 0xF3, 5)) return false;
    out->data[1] = 0xAB;
    out->data[2] = enabled ? 1U : 0U;
    out->data[3] = sync ? 1U : 0U;
    return true;
}
bool mc_velocity_emm(mc_frame_t *out, uint8_t id, int32_t rpm,
                     uint8_t accel, bool sync)
{
    uint32_t mag;
    if (out) memset(out, 0, sizeof(*out));
    if (rpm < -5000 || rpm > 5000) return false;
    if (!begin(out, id, 0xF6, 7)) return false;
    mag = (uint32_t)(rpm < 0 ? -rpm : rpm);
    out->data[1] = rpm < 0 ? 1U : 0U;
    out->data[2] = (uint8_t)(mag >> 8);
    out->data[3] = (uint8_t)mag;
    out->data[4] = accel;
    out->data[5] = sync ? 1U : 0U;
    return true;
}
bool mc_stop(mc_frame_t *out, uint8_t id)
{
    if (!begin(out, id, 0xFE, 4)) return false;
    out->data[1] = 0x98;
    out->data[2] = 0; /* immediate, no deferred synchronized stop */
    return true;
}
bool mc_sync(mc_frame_t *out)
{
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->id = 0;
    out->dlc = 3;
    out->data[0] = 0xFF;
    out->data[1] = 0x66;
    out->data[2] = 0x6B;
    return true;
}
bool mc_read(mc_frame_t *out, uint8_t id, uint8_t opcode)
{
    if (out) memset(out, 0, sizeof(*out));
    if (opcode != 0x1F && opcode != 0x24 && opcode != 0x35 && opcode != 0x36 && opcode != 0x3A)
        return false;
    return begin(out, id, opcode, 2);
}
static bool ack_opcode(uint8_t op)
{ return op == 0xF3 || op == 0xF6 || op == 0xFE || op == 0xFF || op == 0; }
static bool ack_status(uint8_t s)
{ return s == 0x02 || s == 0x12 || s == 0x22 || s == 0xE2 || s == 0xEE || s == 0x9F; }
bool mc_parse_reply(const mc_frame_t *f, mc_reply_t *out)
{
    uint32_t addr;
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    if (!f || f->dlc < 3U || f->dlc > 8U || (f->id & 0xFFU)) return false;
    addr = f->id >> 8;
    if (addr < 1U || addr > 4U || f->data[f->dlc-1U] != 0x6B) return false;
    out->id = (uint8_t)addr;
    out->opcode = f->data[0];
    switch (out->opcode) {
    case 0x36:
        if (f->dlc != 7U || f->data[1] > 1U) return false;
        out->kind = MC_REPLY_POSITION;
        out->position = ((uint32_t)be16(&f->data[2]) << 16) | be16(&f->data[4]);
        if (f->data[1]) out->position = -out->position;
        return true;
    case 0x3A:
        if (f->dlc != 3U) return false;
        out->kind = MC_REPLY_FLAGS; out->flags = f->data[1]; return true;
    case 0x35:
        if (f->dlc != 5U || f->data[1] > 1U) return false;
        out->kind = MC_REPLY_SPEED;
        out->value = (int32_t)be16(&f->data[2]);
        if (f->data[1]) out->value = -out->value;
        return true;
    case 0x24:
        if (f->dlc != 4U) return false;
        out->kind = MC_REPLY_VOLTAGE; out->value = be16(&f->data[1]); return true;
    case 0x1F:
        if (f->dlc != 6U) return false;
        out->kind = MC_REPLY_VERSION;
        out->firmware = be16(&f->data[1]); out->hardware = be16(&f->data[3]); return true;
    default:
        if (!ack_opcode(out->opcode) || f->dlc != 3U || !ack_status(f->data[1])) return false;
        out->kind = MC_REPLY_ACK; out->status = f->data[1]; return true;
    }
}
bool mc_ack_accepted(const mc_reply_t *r)
{ return r && r->kind == MC_REPLY_ACK && r->status == 0x02 && r->opcode != 0; }
