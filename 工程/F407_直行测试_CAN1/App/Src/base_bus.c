#include "base_bus.h"
#include <math.h>
#include <string.h>

enum { WHEELS = 4, READ_RPM = 4, SET_SPEED = 8, SYNC = 12, STATUS = 13 };
static const float pi = 3.14159265359f;
static const int32_t zero_speed[WHEELS] = {0};
static const uint8_t fault_reads[]={0x3a,0x35,0x24};
static void add_released_area(const BaseBus *b,unsigned w,uint32_t now,uint32_t area[2]) {
    int32_t rpm=b->applied[w]*b->c.sign[w];
    area[rpm<0]+=(uint32_t)(rpm<0?-rpm:rpm)*(now-b->applied_ms);
}

static float speed_unit_rpm(const BaseBus *b) {
    return (b && b->c.x_firmware) ? 0.1f : 1.f;
}
float base_pos_per_rev(const BaseBus *b) {
    return (b && b->c.x_firmware) ? 3600.f : 65536.f;
}

BaseConfig base_default_config(void) {
    /* Wheel signs depend on mounting. Confirm them with the wheels lifted.
       The speed scale remains unset until the Emm menu setting is known. */
    BaseConfig c = {
        {1, 3, 2, 4},       /* FL, FR, RL, RR (front points into the lane) */
        {1, -1, 1, -1},     /* forward command sign, in the same order */
        0, 200, 10, false, 40, 80, 200, 200, false, 0
    };
    return c;
}
bool base_init(BaseBus *b, const BaseConfig *c, const NavConfig *nc) {
    unsigned i, ids = 0;
    if (!b || !c || !nav_config_ok(nc) ||
        (c->wire_per_rpm != 0 && c->wire_per_rpm != 1 && c->wire_per_rpm != 10) ||
        (c->x_firmware && c->wire_per_rpm != 10) || !c->wire_limit ||
        c->wire_limit > (c->x_firmware ? 30000u : 5000u) ||
        !c->period_ms || !c->reply_ms || c->fresh_ms < c->period_ms ||
        c->command_ms < c->period_ms)
        return false;
    for (i = 0; i < WHEELS; i++) {
        if (c->id[i] < 1 || c->id[i] > 4 || (c->sign[i] != 1 && c->sign[i] != -1))
            return false;
        ids |= 1U << c->id[i];
    }
    if (ids != 30)
        return false;
    memset(b, 0, sizeof *b);
    b->c = *c;
    b->nav = *nc;
    b->lateral_scale=1.f;
    return true;
}
bool base_start(BaseBus *b, float field_yaw_deg) {
    BaseConfig c = b->c;
    NavConfig nav = b->nav;
    if (b->mode != BASE_OFF || !(fabs(field_yaw_deg) < 100000) ||
        !base_init(b, &c, &nav))
        return false;
    nav_odom_start(&b->od, &nav, field_yaw_deg);
    b->mode = BASE_ENABLE;
    return true;
}
bool base_command_raw(BaseBus *b, const float speed_field[4], uint32_t now) {
    unsigned i;
    float wire_scale, limit, peak = 0, scale;
    if (b->mode != BASE_CYCLE || !speed_field)
        return false;
    wire_scale = b->c.x_firmware ? (float)b->c.wire_per_rpm : 1.f;
    for (i = 0; i < WHEELS; i++) {
        float a = fabsf(speed_field[i]) * wire_scale;
        if (!(a < 100000))
            return false;
        if (a > peak)
            peak = a;
    }
    limit = (float)b->c.wire_limit;
    scale = peak > limit ? limit / peak : 1;
    bool was_moving = memcmp(b->goal, zero_speed, sizeof b->goal) != 0;
    for (i = 0; i < WHEELS; i++) {
        float raw = speed_field[i] * wire_scale * scale * b->c.sign[i];
        b->goal[i] = (int32_t)(raw + (raw >= 0 ? 0.5f : -0.5f));
    }
    if (was_moving && memcmp(b->goal, zero_speed, sizeof b->goal) == 0)
        b->sync_zero = true;
    b->goal_ms = now;
    b->goal_set = true;
    return true;
}
void base_stop(BaseBus *b) {
    if (b->mode == BASE_STOPPING)
        return;
    b->mode = BASE_STOPPING;
    b->idle_waiting = false;
    b->step = 0;
    b->waiting = false;
    b->batch_submitted = false;
    b->od_fresh = false;
    b->stop_confirmed = false;
    b->stop_polled = false;
    memset(b->stop, 0, sizeof b->stop);
    memset(b->goal, 0, sizeof b->goal);
}
const char *base_fault_name(BaseFaultCause cause) {
    switch (cause) {
    case BASE_ERR_NONE: return "NONE";
    case BASE_ERR_REPLY_TIMEOUT: return "REPLY_TIMEOUT";
    case BASE_ERR_COMMAND_AGE: return "COMMAND_AGE";
    case BASE_ERR_TX: return "TX_SUBMIT";
    case BASE_ERR_BUILD_SPEED: return "BUILD_SPEED";
    case BASE_ERR_GENERIC_ACK: return "GENERIC_ACK";
    case BASE_ERR_REJECTED_ACK: return "ACK_REJECTED";
    case BASE_ERR_DRIVE_FLAGS: return "DRIVE_FLAGS";
    case BASE_ERR_ODOM_JUMP: return "ODOM_JUMP";
    default: return "UNKNOWN";
    }
}
static void failed(BaseBus *b, BaseFaultCause cause, uint32_t now, uint8_t id, uint8_t opcode,
                   uint32_t since, uint32_t limit, const mc_frame_t *frame) {
    BaseFaultInfo *d=&b->first_fault;
    if (d->cause==BASE_ERR_NONE) {
        d->cause=cause;
        d->mode=b->mode;
        d->step=b->step;
        d->id=id;
        d->opcode=opcode;
        d->at_ms=now;
        d->since_ms=since;
        d->limit_ms=limit;
        if (frame && frame->dlc && frame->dlc<=sizeof d->frame.data) {
            d->frame.id=frame->id;
            d->frame.dlc=frame->dlc;
            memcpy(d->frame.data,frame->data,frame->dlc);
        }
    }
    b->fault = true;
    base_stop(b);
}
/* Continue tending healthy wheels if another motor or the bus is offline.
   A send failure never counts as an accepted stop. */
static void stop_poll(BaseBus *b, uint32_t now, BaseSend send, void *ctx) {
    if (b->stop_polled && now - b->stop_poll_ms < 2)
        return;
    for (unsigned i = 0; i < 2 * WHEELS; i++) {
        unsigned slot = (b->step + i) % (2 * WHEELS), w = slot % WHEELS;
        BaseWheelStop *s = &b->stop[w];
        mc_frame_t f;
        if (slot < WHEELS) {
            if (s->accepted || (s->submitted && now - s->stop_ms < b->c.reply_ms))
                continue;
            mc_stop(&f, b->c.id[w]);
            s->submitted = send(ctx, &f);
            s->stop_ms = now;
        } else {
            if ((!s->accepted && !s->rejected) || (s->query_op && now - s->query_ms < b->c.reply_ms))
                continue;
            /* A protected drive can reject FE and still answer read-only queries. */
            uint8_t op=!s->accepted && (!s->flags_valid || now-s->flags_ms>=b->c.fresh_ms/2u) ? 0x3a : 0x35;
            if (b->fault_drive.pending==op && b->first_fault.id==b->c.id[w]) continue;
            mc_read(&f, b->c.id[w], op);
            s->query_op = send(ctx, &f) ? op : 0;
            s->query_ms = now;
        }
        b->step = (uint8_t)slot;
        if (slot<WHEELS ? !s->submitted : !s->query_op)
            failed(b,BASE_ERR_TX,now,b->c.id[w],f.data[0],0,0,&f);
        b->step = (uint8_t)((slot + 1) % (2 * WHEELS));
        b->stop_polled = true;
        b->stop_poll_ms = now;
        return;
    }
}
static void fault_drive_poll(BaseBus *b,uint32_t now,BaseSend send,void *ctx) {
    const BaseFaultInfo *f=&b->first_fault;
    BaseFaultDrive *d=&b->fault_drive;
    if (!f->id || f->id>4 || !b->fault || now-f->at_ms<16u) return;
    if (d->pending && now-d->sent_ms<b->c.reply_ms) return;
    d->pending=0;
    if (d->next>=sizeof fault_reads) return;
    uint8_t op=fault_reads[d->next];
    if ((op==0x35 && (d->valid&2)) || (op==0x3a && (d->valid&1))) { ++d->next; return; }
    /* Four emergency stops have first priority. Once they have been submitted,
     * use a spare polling tick for at most three read-only requests per fault. */
    if (b->mode==BASE_STOPPING) {
        if (b->stop_poll_ms==now) return;
        for (unsigned w=0;w<WHEELS;++w) {
            if (!b->stop[w].submitted) return;
            if (b->c.id[w]==f->id && b->stop[w].query_op==op && now-b->stop[w].query_ms<b->c.reply_ms) return;
            if (b->c.id[w]==f->id && op==0x35 && b->stop[w].accepted) {
                /* Use the normal speed monitor, even if the drive is slow
                 * to reply. Continue with voltage without holding up stop. */
                ++d->next; return;
            }
        }
    }
    mc_frame_t frame;
    ++d->next;
    if (mc_read(&frame,f->id,op) && send(ctx,&frame)) {
        d->pending=op; d->sent_ms=now;
    }
}
static bool fault_drive_rx(BaseBus *b,const mc_reply_t *r,uint32_t now) {
    BaseFaultDrive *d=&b->fault_drive;
    if (!d->pending || r->id!=b->first_fault.id || r->opcode!=d->pending ||
        now-d->sent_ms>=b->c.reply_ms) return false;
    switch (r->kind) {
    case MC_REPLY_FLAGS: d->flags=r->flags; d->flags_ms=now; d->valid|=1; break;
    case MC_REPLY_SPEED: d->rpm=r->value; d->speed_ms=now; d->valid|=2; break;
    case MC_REPLY_VOLTAGE: d->mv=(uint16_t)r->value; d->voltage_ms=now; d->valid|=4; break;
    default: return false;
    }
    d->pending=0;
    return true;
}
static bool has_stop_evidence(const BaseBus *b, const BaseWheelStop *s, uint32_t now) {
    return s->accepted || (b->fault && s->rejected && s->flags_valid && (s->flags&8u) &&
                           now-s->flags_ms<=b->c.fresh_ms);
}
static bool stop_rx(BaseBus *b, const mc_reply_t *r, const mc_frame_t *frame, uint32_t now) {
    unsigned w = 0;
    while (w < WHEELS && b->c.id[w] != r->id)
        ++w;
    if (w == WHEELS)
        return false;
    BaseWheelStop *s = &b->stop[w];
    if (r->opcode == 0xfe && r->kind==MC_REPLY_ACK && s->submitted && now - s->stop_ms < b->c.reply_ms) {
        if (mc_ack_accepted(r)) s->accepted = true;
        else if (r->status==0xe2) s->rejected = true;
        return true;
    }
    if (!s->query_op || r->opcode!=s->query_op || now-s->query_ms>=b->c.reply_ms)
        return false;
    s->query_op=0;
    BaseFaultDrive *d=&b->fault_drive;
    if (r->kind==MC_REPLY_FLAGS) {
        s->flags_valid=true; s->flags=r->flags; s->flags_ms=now;
        if ((r->flags&8u) && !b->fault)
            failed(b,BASE_ERR_DRIVE_FLAGS,now,r->id,r->opcode,0,0,frame);
        if (b->fault && r->id==b->first_fault.id && !(d->valid&1u)) {
            d->flags=r->flags; d->flags_ms=now; d->valid|=1;
        }
        if (!has_stop_evidence(b,s,now)) {
            s->saw_zero=s->confirmed=b->stop_confirmed=false;
        }
        return true;
    }
    if (r->kind!=MC_REPLY_SPEED) return false;
    if (b->fault && r->id==b->first_fault.id && !(d->valid&2)) {
        d->rpm=r->value; d->speed_ms=now; d->valid|=2;
    }
    b->speed_rpm[w] = (float)r->value * speed_unit_rpm(b) * b->c.sign[w];
    b->speed_ms[w] = now;
    b->speed_mask |= (uint8_t)(1u<<w);
    b->stop_confirmed = false;
    if (r->value != 0 || !has_stop_evidence(b,s,now)) {
        s->saw_zero = s->confirmed = false;
    } else {
        if (!s->saw_zero || now - s->speed_ms > b->c.fresh_ms) {
            s->zero_since = now;
            s->confirmed = false;
        }
        s->saw_zero = true;
        if (now - s->zero_since >= 40)
            s->confirmed = true;
    }
    s->speed_ms = now;
    for (w = 0; w < WHEELS; w++)
        if (!b->stop[w].confirmed || now - b->stop[w].speed_ms > b->c.fresh_ms ||
            !has_stop_evidence(b,&b->stop[w],now))
            return true;
    b->stop_confirmed = true;
    if (!b->monitor_stopped) b->mode = b->fault ? BASE_FAULT : BASE_OFF;
    return true;
}
static void advance(BaseBus *b) {
    b->waiting = false;
    ++b->step;
    if (b->mode == BASE_ENABLE && b->step == WHEELS) {
        b->mode = BASE_CYCLE;
        b->step = 0;
        b->cycle_ms = b->sent_ms - b->c.period_ms;
    } else if (b->mode == BASE_CYCLE && b->step > STATUS) {
        b->step = 0;
        b->diag_wheel = (uint8_t)((b->diag_wheel + 1) % WHEELS);
    }
}
void base_poll(BaseBus *b, uint32_t now, BaseSend send, void *context) {
    mc_frame_t f;
    unsigned w;
    if (!send || b->mode == BASE_OFF)
        return;
    if (b->mode==BASE_FAULT) { fault_drive_poll(b,now,send,context); return; }
    if (b->waiting && (uint32_t)(now - b->sent_ms) >= b->c.reply_ms)
        failed(b,BASE_ERR_REPLY_TIMEOUT,now,b->expect_id,b->expect_op,
               now-b->sent_ms,b->c.reply_ms,&b->ignored_reply);
    if (b->mode == BASE_CYCLE && b->goal_set && (uint32_t)(now - b->goal_ms) > b->c.command_ms)
        failed(b,BASE_ERR_COMMAND_AGE,now,0,0,now-b->goal_ms,b->c.command_ms,NULL);
    if (b->mode == BASE_STOPPING) {
        stop_poll(b, now, send, context);
        fault_drive_poll(b,now,send,context);
        return;
    }
    if (b->waiting)
        return;
    /* Consume the one outstanding reply before reusing its motor ID/opcode.
       Abandon an unsynchronized motion batch and stage zeros on ALL wheels. */
    if (b->mode == BASE_CYCLE && b->sync_zero &&
        (b->step < SET_SPEED || b->step > SYNC || memcmp(b->batch, zero_speed, sizeof b->batch) != 0)) {
        b->step = SET_SPEED;
        memcpy(b->batch, zero_speed, sizeof b->batch);
    }
    if (b->mode == BASE_CYCLE && b->step == SET_SPEED) {
        uint16_t active_accel = b->c.x_firmware ? b->c.x_accel : (uint16_t)b->c.emm_accel;
        bool same_vel = memcmp(b->batch, b->goal, sizeof b->batch) == 0;
        bool both_zero = same_vel && memcmp(b->goal, zero_speed, sizeof b->goal) == 0;
        if (b->c.skip_unchanged_velocity && !b->sync_zero && b->batch_submitted &&
            same_vel && (b->batch_accel == active_accel || both_zero)) {
            b->step = STATUS;
        } else {
            b->batch_submitted = false;
            b->batch_accel = active_accel;
            if (!b->sync_zero)
                memcpy(b->batch, b->goal, sizeof b->batch);
        }
    }
    w = b->step % WHEELS;
    if (b->mode == BASE_ENABLE)
        mc_enable(&f, b->c.id[w], true, false);
    else if (b->step < READ_RPM) {
        if (b->step == 0) {
            if ((uint32_t)(now - b->cycle_ms) < b->c.period_ms)
                return;
            b->cycle_ms = now;
        }
        mc_read(&f, b->c.id[w], 0x36);
    } else if (b->step < SET_SPEED)
        mc_read(&f, b->c.id[w], 0x35);
    else if (b->step < SYNC) {
        bool built = b->c.x_firmware
            ? mc_velocity_x(&f, b->c.id[w], b->batch[w], b->batch_accel, true)
            : mc_velocity_emm(&f, b->c.id[w], b->batch[w], (uint8_t)b->batch_accel, true);
        if (!built) {
            failed(b,BASE_ERR_BUILD_SPEED,now,b->c.id[w],0xf6,0,0,NULL);
            return;
        }
    } else if (b->step == SYNC) {
        mc_sync(&f);
        if (!send(context, &f)) {
            failed(b,BASE_ERR_TX,now,0,0xff,0,0,&f);
            return;
        }
        if (b->track_start_orders) {
            for (unsigned i=0;i<WHEELS;++i) add_released_area(b,i,now,b->order_area[i]);
            b->applied_ms=now;
        }
        memcpy(b->applied,b->batch,sizeof b->applied);
        b->sync_zero = false;
        b->batch_submitted = true; /* four accepted F6 replies and a queued broadcast FF */
        advance(b);
        return;
    } else
        mc_read(&f, b->c.id[b->diag_wheel], 0x3A);
    b->sent_ms = now;
    b->expect_id = (uint8_t)(f.id >> 8);
    b->expect_op = f.data[0];
    b->ignored_reply.dlc=0;
    b->waiting = true;
    if (!send(context, &f))
        failed(b,BASE_ERR_TX,now,b->expect_id,b->expect_op,0,0,&f);
}
void base_idle_wheel_poll(BaseBus *b,uint32_t now,BaseSend send,void *context,bool read_idle_flags) {
    bool fault_idle=b->mode==BASE_FAULT && b->stop_confirmed;
    if ((!fault_idle && b->mode!=BASE_OFF) || now-b->idle_query_ms<(b->idle_waiting?b->c.reply_ms:10u)) return;
    if (fault_idle && (b->fault_drive.pending || (b->first_fault.id && b->fault_drive.next<sizeof fault_reads))) return;
    b->idle_wheel=(uint8_t)((b->idle_wheel+1u)%WHEELS);
    if ((!fault_idle && !read_idle_flags) || !b->idle_op) b->idle_op=0x35;
    else if (!b->idle_wheel) b->idle_op=b->idle_op==0x35 ? 0x3a : 0x35;
    mc_frame_t q;
    mc_read(&q,b->c.id[b->idle_wheel],b->idle_op);
    b->idle_waiting=send(context,&q);
    b->idle_query_ms=now;
}
void base_idle_speed_poll(BaseBus *b,uint32_t now,BaseSend send,void *context) {
    base_idle_wheel_poll(b,now,send,context,false);
}
bool base_fault_ready(const BaseBus *b, uint32_t now) {
    if (b->mode!=BASE_FAULT || !b->stop_confirmed || b->speed_mask!=15u) return false;
    for (unsigned w=0;w<WHEELS;++w) {
        const BaseWheelStop *s=&b->stop[w];
        if (!s->flags_valid || now-s->flags_ms>b->c.fresh_ms || (s->flags&8u) ||
            now-b->speed_ms[w]>b->c.fresh_ms || b->speed_rpm[w]!=0.f) return false;
    }
    return true;
}
bool base_rx(BaseBus *b, const mc_frame_t *f, bool extended, bool remote, uint32_t now) {
    mc_reply_t r;
    unsigned w = b->step % WHEELS;
    if (!extended || remote || !f)
        return false;
    bool expected=b->waiting && f->id==((uint32_t)b->expect_id<<8) &&
                  f->dlc && f->dlc<=8u && (f->data[0]==b->expect_op || f->data[0]==0);
    if (!mc_parse_reply(f, &r)) {
        if (expected) b->ignored_reply=*f;
        return false;
    }
    if ((b->mode==BASE_STOPPING || b->mode==BASE_FAULT) && fault_drive_rx(b,&r,now)) return true;
    if (b->mode == BASE_STOPPING)
        return stop_rx(b, &r, f, now);
    if ((b->mode==BASE_OFF || b->mode==BASE_FAULT) && b->idle_waiting && r.opcode==b->idle_op &&
        r.id==b->c.id[b->idle_wheel] && now-b->idle_query_ms<b->c.reply_ms) {
        w=b->idle_wheel;
        if (r.kind==MC_REPLY_FLAGS) {
            b->stop[w].flags_valid=true; b->stop[w].flags=r.flags; b->stop[w].flags_ms=now;
        } else if (r.kind==MC_REPLY_SPEED) {
            b->speed_rpm[w]=(float)r.value*speed_unit_rpm(b)*b->c.sign[w];
            b->speed_ms[w]=now;
            b->speed_mask|=(uint8_t)(1u<<w);
        } else return false;
        b->idle_waiting=false;
        return true;
    }
    if (!b->waiting || r.id != b->expect_id)
        return false;
    if ((uint32_t)(now - b->sent_ms) >= b->c.reply_ms) {
        if (expected) b->ignored_reply=*f;
        return false;
    }
    if (r.opcode == 0 && r.kind == MC_REPLY_ACK) {
        failed(b,BASE_ERR_GENERIC_ACK,now,b->expect_id,b->expect_op,now-b->sent_ms,b->c.reply_ms,f);
        return true;
    }
    if (r.opcode != b->expect_op)
        return false;
    if (r.kind == MC_REPLY_ACK) {
        if (r.status == 0x9F) {
            b->ignored_reply=*f;
            return false; /* asynchronous completion is not our acceptance */
        }
        if (!mc_ack_accepted(&r)) {
            failed(b,BASE_ERR_REJECTED_ACK,now,b->expect_id,b->expect_op,now-b->sent_ms,b->c.reply_ms,f);
            return true;
        }
    } else if (r.kind == MC_REPLY_POSITION) {
        b->pos_ms[w] = now;
        b->position[w] = r.position * b->c.sign[w];
        if (b->track_start_orders) {
            BaseOrderSample *s=&b->position_order[w];
            s->ms=now;
            memcpy(s->area,b->order_area[w],sizeof s->area);
            add_released_area(b,w,now,s->area);
        }
        if (w == WHEELS - 1) {
            memcpy(b->snapshot, b->position, sizeof b->snapshot);
            if (b->track_start_orders)
                memcpy(b->snapshot_order,b->position_order,sizeof b->snapshot_order);
            if (b->pos_mask == 15u || b->od_fresh)
                b->sample_interval_ms = now - b->sample_ms;
            b->sample_ms = now;
            b->pos_mask = 15;
        }
    } else if (r.kind == MC_REPLY_SPEED) {
        b->speed_ms[w] = now;
        b->speed_rpm[w] = (float)r.value * speed_unit_rpm(b) * b->c.sign[w];
        b->speed_mask |= (uint8_t)(1U << w);
    } else if (r.kind == MC_REPLY_FLAGS) {
        /* Emm 0x3A bit 2 reports raw load even during normal low-speed motion.
           Bit 3 reports protection actually activated by the drive. */
        if (!(r.flags & 1u) || (r.flags & 8u)) {
            failed(b,BASE_ERR_DRIVE_FLAGS,now,b->expect_id,b->expect_op,now-b->sent_ms,b->c.reply_ms,f);
            return true;
        }
        BaseWheelStop *s=&b->stop[b->diag_wheel];
        s->flags_valid=true; s->flags=r.flags; s->flags_ms=now;
    } else
        return false;
    advance(b);
    return true;
}
void base_nav_feedback(BaseBus *b, NavInput *in, float field_yaw_deg) {
    unsigned i;
    float mm_per_turn = pi * b->nav.wheel_diameter, wheel[4];
    bool all_fresh = true;
    in->x_mm = b->od.x_mm;
    in->y_mm = b->od.y_mm;
    in->odom_ok = false;
    in->vx_mm_s = 0;
    in->vy_mm_s = 0;
    in->peak_wheel_mm_s = 0;
    if (b->mode != BASE_CYCLE || !in->yaw_ok || !(fabs(field_yaw_deg) < 100000))
        return;
    if (b->pos_mask == 15) {
        if (b->zero_set) {
            float dt = (b->sample_ms - b->od_ms) * .001f;
            float max_rpm = (float)b->c.wire_limit / (b->c.wire_per_rpm ? (float)b->c.wire_per_rpm : 1.f);
            float max_delta =
                mm_per_turn * (.07f + 1.4f * max_rpm * dt / 60);
            float pos_per_rev = base_pos_per_rev(b);
            for (i = 0; i < WHEELS; i++) {
                wheel[i] = (float)(b->snapshot[i] - b->last_position[i]) * (mm_per_turn / pos_per_rev);
                if (fabs(wheel[i]) > max_delta) {
                    if (b->first_fault.cause==BASE_ERR_NONE) {
                        b->first_fault.delta_mm=wheel[i];
                        b->first_fault.limit_mm=max_delta;
                    }
                    failed(b,BASE_ERR_ODOM_JUMP,in->now_ms,b->c.id[i],0x36,
                           b->sample_ms-b->od_ms,0,NULL);
                    return;
                }
            }
            b->raw_y_mm+=nav_scaled_odometry_step(&b->od,wheel,field_yaw_deg,b->lateral_scale);
        } else {
            b->zero_set = true;
            b->od.previous_yaw = field_yaw_deg;
        }
        memcpy(b->last_position, b->snapshot, sizeof b->snapshot);
        b->pos_mask = 0;
        b->od_ms = b->sample_ms;
        b->od_fresh = true;
    }
    for (i = 0; i < WHEELS; i++) {
        if ((uint32_t)(in->now_ms - b->pos_ms[i]) > b->c.fresh_ms ||
            (uint32_t)(in->now_ms - b->speed_ms[i]) > b->c.fresh_ms)
            all_fresh = false;
        wheel[i] = b->speed_rpm[i] * (mm_per_turn / 60.f);
        float speed = fabsf(wheel[i]);
        if (speed > in->peak_wheel_mm_s)
            in->peak_wheel_mm_s = speed;
    }
    in->odom_ok = b->od_fresh && b->speed_mask == 15 && all_fresh &&
                  (uint32_t)(in->now_ms - b->od_ms) <= b->c.fresh_ms;
    in->odom_age_ms = in->now_ms - b->od_ms;
    in->odom_field_yaw_deg = b->od.previous_yaw;
    in->x_mm = b->od.x_mm;
    in->y_mm = b->od.y_mm;
    in->vx_mm_s = (wheel[0] + wheel[1] + wheel[2] + wheel[3]) * .25f;
    in->vy_mm_s = (-wheel[0] + wheel[1] + wheel[2] - wheel[3]) * .25f*b->lateral_scale;
}
