#include "base_bus.h"
#include <math.h>
#include <string.h>

enum { WHEELS = 4, READ_RPM = 4, SET_SPEED = 8, SYNC = 12, STATUS = 13 };
static const float pi = 3.14159265359f;
static const int32_t zero_speed[WHEELS] = {0};

BaseConfig base_default_config(void) {
    /* Wheel signs depend on mounting. Confirm them with the wheels lifted.
       The speed scale remains unset until the Emm menu setting is known. */
    BaseConfig c = {
        {1, 3, 2, 4},       /* FL, FR, RL, RR (front points into the lane) */
        {1, -1, 1, -1},     /* forward command sign, in the same order */
        0, 200, 10, 40, 80, 200, 200
    };
    return c;
}
bool base_init(BaseBus *b, const BaseConfig *c, const NavConfig *nc) {
    unsigned i, ids = 0;
    if (!b || !c || !nav_config_ok(nc) ||
        (c->wire_per_rpm != 0 && c->wire_per_rpm != 1 && c->wire_per_rpm != 10) || !c->wire_limit ||
        c->wire_limit > 5000 || !c->period_ms || !c->reply_ms || c->fresh_ms < c->period_ms ||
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
    return true;
}
bool base_start(BaseBus *b, float field_yaw_deg) {
    BaseConfig c = b->c;
    NavConfig nav = b->nav;
    if (b->mode != BASE_OFF || !c.wire_per_rpm || !(fabs(field_yaw_deg) < 100000) ||
        !base_init(b, &c, &nav))
        return false;
    nav_odom_start(&b->od, &nav, field_yaw_deg);
    b->mode = BASE_ENABLE;
    return true;
}
bool base_command(BaseBus *b, const float wheel_rpm[4], uint32_t now) {
    unsigned i;
    float limit, peak = 0, scale;
    if (b->mode != BASE_CYCLE || !wheel_rpm)
        return false;
    for (i = 0; i < WHEELS; i++) {
        float a = (float)fabs(wheel_rpm[i]);
        if (!(a < 100000))
            return false;
        if (a > peak)
            peak = a;
    }
    limit = (float)b->c.wire_limit / b->c.wire_per_rpm;
    scale = b->c.wire_per_rpm * (peak > limit ? limit / peak : 1);
    bool was_moving = memcmp(b->goal, zero_speed, sizeof b->goal) != 0;
    for (i = 0; i < WHEELS; i++) {
        float raw = wheel_rpm[i] * scale * b->c.sign[i];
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
    b->step = 0;
    b->waiting = false;
    b->od_fresh = false;
    b->stop_confirmed = false;
    b->stop_polled = false;
    memset(b->stop, 0, sizeof b->stop);
    memset(b->goal, 0, sizeof b->goal);
}
static void failed(BaseBus *b) {
    b->fault = true;
    base_stop(b);
}
/* Continue tending healthy wheels if another motor or the bus is offline.
   A send failure never counts as an accepted stop. */
static void stop_poll(BaseBus *b, uint32_t now, BaseSend send, void *ctx) {
    if (b->stop_polled && now - b->stop_poll_ms < 2)
        return;
    for (unsigned i = 0; i < 2 * WHEELS; i++) {
        unsigned slot = b->step, w = slot % WHEELS;
        BaseWheelStop *s = &b->stop[w];
        mc_frame_t f;
        b->step = (uint8_t)((slot + 1) % (2 * WHEELS));
        if (slot < WHEELS) {
            if (s->accepted || (s->submitted && now - s->stop_ms < b->c.reply_ms))
                continue;
            mc_stop(&f, b->c.id[w]);
            s->submitted = send(ctx, &f);
            s->stop_ms = now;
            if (!s->submitted)
                b->fault = true;
        } else {
            if (!s->accepted || (s->query_pending && now - s->query_ms < b->c.reply_ms))
                continue;
            mc_read(&f, b->c.id[w], 0x35);
            s->query_pending = send(ctx, &f);
            s->query_ms = now;
            if (!s->query_pending)
                b->fault = true;
        }
        b->stop_polled = true;
        b->stop_poll_ms = now;
        return;
    }
}
static bool stop_rx(BaseBus *b, const mc_reply_t *r, uint32_t now) {
    unsigned w = 0;
    while (w < WHEELS && b->c.id[w] != r->id)
        ++w;
    if (w == WHEELS)
        return false;
    BaseWheelStop *s = &b->stop[w];
    if (r->opcode == 0xfe && mc_ack_accepted(r) && s->submitted && now - s->stop_ms < b->c.reply_ms) {
        s->accepted = true;
        return true;
    }
    if (r->kind != MC_REPLY_SPEED || !s->accepted || !s->query_pending ||
        now - s->query_ms >= b->c.reply_ms)
        return false;
    s->query_pending = false;
    if (r->value != 0) {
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
        if (!b->stop[w].confirmed || now - b->stop[w].speed_ms > b->c.fresh_ms)
            return true;
    b->stop_confirmed = true;
    b->mode = b->fault ? BASE_FAULT : BASE_OFF;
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
    if (!send || b->mode == BASE_OFF || b->mode == BASE_FAULT)
        return;
    if (b->waiting && (uint32_t)(now - b->sent_ms) >= b->c.reply_ms)
        failed(b);
    if (b->mode == BASE_CYCLE && b->goal_set && (uint32_t)(now - b->goal_ms) > b->c.command_ms)
        failed(b);
    if (b->mode == BASE_STOPPING) {
        stop_poll(b, now, send, context);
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
        if (b->step == SET_SPEED && !b->sync_zero)
            memcpy(b->batch, b->goal, sizeof b->batch);
        if (!mc_velocity_emm(&f, b->c.id[w], b->batch[w], b->c.emm_accel, true)) {
            failed(b);
            return;
        }
    } else if (b->step == SYNC) {
        mc_sync(&f);
        if (!send(context, &f)) {
            failed(b);
            return;
        }
        b->sync_zero = false;
        advance(b);
        return;
    } else
        mc_read(&f, b->c.id[b->diag_wheel], 0x3A);
    b->sent_ms = now;
    b->expect_id = (uint8_t)(f.id >> 8);
    b->expect_op = f.data[0];
    b->waiting = true;
    if (!send(context, &f))
        failed(b);
}
bool base_rx(BaseBus *b, const mc_frame_t *f, bool extended, bool remote, uint32_t now) {
    mc_reply_t r;
    unsigned w = b->step % WHEELS;
    if (!extended || remote || !mc_parse_reply(f, &r))
        return false;
    if (b->mode == BASE_STOPPING)
        return stop_rx(b, &r, now);
    if (!b->waiting || r.id != b->expect_id || (uint32_t)(now - b->sent_ms) >= b->c.reply_ms)
        return false;
    if (r.opcode == 0 && r.kind == MC_REPLY_ACK) {
        failed(b);
        return true;
    }
    if (r.opcode != b->expect_op)
        return false;
    if (r.kind == MC_REPLY_ACK) {
        if (r.status == 0x9F)
            return false; /* asynchronous completion is not our acceptance */
        if (!mc_ack_accepted(&r)) {
            failed(b);
            return true;
        }
    } else if (r.kind == MC_REPLY_POSITION) {
        b->pos_ms[w] = now;
        b->position[w] = r.position * b->c.sign[w];
        if (w == WHEELS - 1) {
            memcpy(b->snapshot, b->position, sizeof b->snapshot);
            b->sample_ms = now;
            b->pos_mask = 15;
        }
    } else if (r.kind == MC_REPLY_SPEED) {
        b->speed_ms[w] = now;
        b->speed_rpm[w] = (float)r.value * b->c.sign[w];
        b->speed_mask |= (uint8_t)(1U << w);
    } else if (r.kind == MC_REPLY_FLAGS) {
        if (!(r.flags & 1U) || (r.flags & 12U)) {
            failed(b);
            return true;
        }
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
            float max_delta =
                mm_per_turn * (.07f + 1.4f * ((float)b->c.wire_limit / b->c.wire_per_rpm) * dt / 60);
            for (i = 0; i < WHEELS; i++) {
                wheel[i] = (float)(b->snapshot[i] - b->last_position[i]) * (mm_per_turn / 65536.f);
                if (fabs(wheel[i]) > max_delta) {
                    failed(b);
                    return;
                }
            }
            nav_odometry_step(&b->od, wheel, field_yaw_deg);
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
    in->vy_mm_s = (-wheel[0] + wheel[1] + wheel[2] - wheel[3]) * .25f;
}
