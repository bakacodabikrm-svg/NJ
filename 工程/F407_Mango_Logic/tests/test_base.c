#include "../base_bus.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(x)                                                                                       \
    do {                                                                                               \
        if (!(x)) {                                                                                    \
            printf("base failure line %d: %s\n", __LINE__, #x);                                        \
            return 1;                                                                                  \
        }                                                                                              \
    } while (0)
typedef struct {
    mc_frame_t frame;
    unsigned count;
} FakeTx;
static bool send_frame(void *ctx, const mc_frame_t *f) {
    FakeTx *tx = (FakeTx *)ctx;
    tx->frame = *f;
    tx->count++;
    return true;
}
static void ack(mc_frame_t *r, uint8_t op, uint32_t id, uint8_t status) {
    r->id = id;
    r->dlc = 3;
    r->data[0] = op;
    r->data[1] = status;
    r->data[2] = 0x6B;
}
static int batch(bool strafe_left) {
    /* Physical installed IDs 1=FL, 2=RL, 3=FR, 4=RR. Motor raw signs
       below are independent of the controller's wheel-index configuration. */
    static const int forward_by_id[] = {1, 1, -1, -1};
    static const int left_by_id[] = {-1, 1, -1, 1};
    const int *raw_sign = strafe_left ? left_by_id : forward_by_id;
    BaseConfig c = base_default_config();
    NavConfig nc = nav_default_config();
    BaseBus b;
    FakeTx tx = {0};
    NavInput in = {0};
    mc_frame_t r;
    unsigned now, n = 0, ack_ids = 0, sync = 0;
    bool moving = false;
    float request[4];
    bool saw_motion = false;
    nav_mix(&nc, strafe_left ? 0.f : 100.f, strafe_left ? 100.f : 0.f, 0.f, request);
    CHECK(base_init(&b, &c, &nc));
    CHECK(!base_start(&b, 0));
    c.wire_per_rpm = 10;
    CHECK(base_init(&b, &c, &nc) && base_start(&b, 0));
    in.yaw_ok = true;
    for (now = 0; now < 180; now++) {
        unsigned id, op;
        int sign;
        in.now_ms = now;
        base_nav_feedback(&b, &in, 0);
        if (in.odom_ok) {
            CHECK(base_command(&b, request, now));
            moving = true;
        }
        base_poll(&b, now, send_frame, &tx);
        if (tx.count == n)
            continue;
        n = tx.count;
        id = tx.frame.id >> 8;
        op = tx.frame.data[0];
        if (op == 0xff) {
            CHECK(ack_ids == 15 && tx.frame.id == 0);
            sync++;
            ack_ids = 0;
            continue;
        }
        CHECK(id >= 1 && id <= 4);
        sign = raw_sign[id - 1];
        if (op == 0x36) {
            uint32_t v = sync * 256; /* signed actual rotor position, not requested movement */
            r.id = tx.frame.id;
            r.dlc = 7;
            r.data[0] = 0x36;
            r.data[1] = sign < 0;
            r.data[2] = v >> 24;
            r.data[3] = (v >> 16) & 255;
            r.data[4] = (v >> 8) & 255;
            r.data[5] = v & 255;
            r.data[6] = 0x6B;
        } else if (op == 0x35) {
            r.id = tx.frame.id;
            r.dlc = 5;
            r.data[0] = 0x35;
            r.data[1] = sign < 0;
            r.data[2] = 0;
            r.data[3] = 12;
            r.data[4] = 0x6B;
        } else if (op == 0x3A) {
            ack(&r, op, tx.frame.id, 1);
        } else {
            if (op == 0xF6) {
                unsigned raw = tx.frame.data[2] * 256U + tx.frame.data[3];
                unsigned id_bit = 1U << (id - 1);
                CHECK(!(ack_ids & id_bit) && tx.frame.data[5] == 1);
                if (raw) {
                    CHECK(raw == 200 && tx.frame.data[1] == (sign < 0));
                    saw_motion = true;
                }
                ack_ids |= id_bit;
            } else
                CHECK(op == 0xF3);
            ack(&r, op, tx.frame.id, 2);
        }
        CHECK(!base_rx(&b, &r, false, false, now));
        CHECK(!base_rx(&b, &r, true, true, now));
        CHECK(base_rx(&b, &r, true, false, now));
    }
    CHECK(moving && saw_motion && sync >= 3 && in.odom_ok);
    if (strafe_left) {
        CHECK(fabs(in.x_mm - 200) < .01 && in.y_mm > -499 && in.y_mm < -490);
        CHECK(fabs(in.vx_mm_s) < .01 && fabs(in.vy_mm_s - 47.1239) < .05);
    } else {
        CHECK(in.x_mm > 201 && in.x_mm < 210 && fabs(in.y_mm + 500) < .01);
        CHECK(fabs(in.vx_mm_s - 47.1239) < .05 && fabs(in.vy_mm_s) < .01);
    }
    /* Body averages alone hide both a single coasting wheel and opposing pairs. */
    memset(b.speed_rpm, 0, sizeof b.speed_rpm);
    for (unsigned i = 0; i < 4; ++i) {
        b.speed_rpm[i] = -5;
        base_nav_feedback(&b, &in, 0);
        CHECK(in.odom_ok && fabs(in.vx_mm_s) < 6 && fabs(in.vy_mm_s) < 6);
        CHECK(fabs(in.peak_wheel_mm_s - 19.635f) < .01 && !nav_is_stopped(&in));
        b.speed_rpm[i] = 0;
    }
    b.speed_rpm[NAV_FL] = b.speed_rpm[NAV_FR] = 10;
    b.speed_rpm[NAV_RL] = b.speed_rpm[NAV_RR] = -10;
    base_nav_feedback(&b, &in, 0);
    CHECK(in.vx_mm_s == 0 && in.vy_mm_s == 0 && !nav_is_stopped(&in));
    memset(b.speed_rpm, 0, sizeof b.speed_rpm);
    b.speed_rpm[NAV_RR] = 1; /* about 3.93 mm/s, within the existing tolerance */
    base_nav_feedback(&b, &in, 0);
    CHECK(nav_is_stopped(&in));
    in.yaw_rate_dps = 3;
    CHECK(!nav_is_stopped(&in));
    in.yaw_rate_dps = 0;
    in.now_ms = 1000;
    base_nav_feedback(&b, &in, 0);
    CHECK(!in.odom_ok && !nav_is_stopped(&in));
    base_poll(&b, 1000, send_frame, &tx);
    CHECK(tx.frame.data[0] == 0xfe && b.fault);
    base_poll(&b, 1001, send_frame, &tx);
    base_poll(&b, 1002, send_frame, &tx);
    base_poll(&b, 1003, send_frame, &tx);
    CHECK(b.mode == BASE_STOPPING && !b.stop_confirmed); /* no drive ACKs arrived */
    return 0;
}

/* The drive caches the last acknowledged F6 per wheel and executes it on FF. */
static int stop_before_sync(unsigned cut_after, bool stop_after_ack) {
    BaseBus b;
    BaseConfig c = base_default_config();
    NavConfig nc = nav_default_config();
    FakeTx tx = {0};
    const float move[4] = {70,70,70,70}, zero[4] = {0};
    unsigned now = 0, writes = 0, zero_mask = 0, syncs = 0;
    unsigned cached[4] = {0};
    bool interrupted = false;
    c.wire_per_rpm = 1;
    CHECK(base_init(&b, &c, &nc) && base_start(&b, 0));
    for (; now < 1000; ++now) {
        /* Repeated nonzero goals after a one-tick stop must not cancel it. */
        if (b.mode == BASE_CYCLE)
            CHECK(base_command(&b, move, now));
        unsigned count = tx.count;
        base_poll(&b, now, send_frame, &tx);
        if (count == tx.count)
            continue;
        unsigned op = tx.frame.data[0];
        if (op == 0xff) {
            CHECK(interrupted && zero_mask == 15 && !b.fault);
            for (unsigned w = 0; w < 4; ++w)
                CHECK(cached[w] == (syncs == 0 ? 0 : 70));
            if (++syncs == 2)
                return 0;
            continue;
        }
        mc_frame_t r = {0};
        r.id = tx.frame.id;
        unsigned w = (r.id >> 8) - 1;
        CHECK(w < 4);
        bool cut = false;
        if (op == 0x36 || op == 0x35) {
            r.dlc = op == 0x36 ? 7 : 5;
            r.data[0] = (uint8_t)op;
            r.data[r.dlc - 1] = 0x6b;
        } else {
            if (op == 0xf6) {
                cached[w] = 256u * tx.frame.data[2] + tx.frame.data[3];
                CHECK(tx.frame.data[5] == 1);
                if (!interrupted)
                    cut = (++writes == cut_after);
                else if (syncs == 0) {
                    CHECK(cached[w] == 0);
                    zero_mask |= 1u << w;
                }
            }
            ack(&r, (uint8_t)op, r.id, op == 0x3a ? 1 : 2);
        }
        if (cut && !stop_after_ack) {
            CHECK(base_command(&b, zero, now));
            base_poll(&b, now + 1, send_frame, &tx);
            CHECK(tx.count == count + 1);
            now += 50; /* in-flight F6 response is late but valid */
        }
        CHECK(base_rx(&b, &r, true, false, now));
        if (cut) {
            if (stop_after_ack)
                CHECK(base_command(&b, zero, now));
            interrupted = true;
        }
    }
    return 1;
}

typedef struct {
    FakeTx bus;
    unsigned attempts[4];
    bool fail;
} StopWire;
static bool unreliable(void *ctx, const mc_frame_t *f) {
    StopWire *s = ctx;
    unsigned idx = (f->id >> 8) - 1;
    send_frame(&s->bus, f);
    s->fail = false;
    if (f->data[0] == 0xfe) {
        ++s->attempts[idx];
        s->fail = idx == 0 && s->attempts[idx] <= 2;
    }
    return !s->fail;
}
static int stop_transaction(void) {
    BaseBus b;
    BaseConfig c = base_default_config();
    NavConfig n = nav_default_config();
    StopWire trace = {0};
    mc_frame_t reply;
    unsigned count = 0, end = 0;
    CHECK(base_init(&b, &c, &n));
    base_stop(&b);
    for (unsigned ms = 0; ms < 500; ms++) {
        base_poll(&b, ms, unreliable, &trace);
        if (ms < 150)
            CHECK(!b.stop_confirmed && b.mode == BASE_STOPPING);
        if (count == trace.bus.count)
            continue;
        count = trace.bus.count;
        unsigned id = trace.bus.frame.id >> 8, op = trace.bus.frame.data[0];
        if (trace.fail || (id == 3 && ms < 150))
            continue;
        if (op == 0xfe)
            ack(&reply, 0xfe, id << 8, 2);
        else {
            CHECK(op == 0x35);
            reply.id = id << 8;
            reply.dlc = 5;
            reply.data[0] = 0x35;
            reply.data[1] = 0;
            reply.data[2] = 0;
            reply.data[3] = (id == 4 && ms < 130) ? 12 : 0;
            reply.data[4] = 0x6B;
        }
        CHECK(base_rx(&b, &reply, true, false, ms));
        if (b.stop_confirmed) {
            end = ms;
            break;
        }
    }
    CHECK(end >= 190 && b.mode == BASE_FAULT && b.stop_confirmed && trace.attempts[0] >= 3 &&
          trace.attempts[2] >= 2 && trace.attempts[1] >= 1);
    return 0;
}
int main(void) {
    BaseConfig c = base_default_config();
    NavConfig nc = nav_default_config();
    BaseBus b;
    FakeTx tx = {0};
    mc_frame_t r;
    c.wire_per_rpm = 1;
    CHECK(base_init(&b, &c, &nc) && base_start(&b, 0));
    base_poll(&b, 10, send_frame, &tx);
    CHECK(tx.count == 1 && tx.frame.data[0] == 0xf3);
    ack(&r, 0xf3, 1U << 8, 0x9f);
    CHECK(!base_rx(&b, &r, true, false, 11));
    base_poll(&b, 20, send_frame, &tx);
    CHECK(tx.count == 1);
    base_poll(&b, 90, send_frame, &tx);
    CHECK(tx.frame.data[0] == 0xfe && b.fault);
    c.id[1] = 1;
    CHECK(!base_init(&b, &c, &nc));
    CHECK(batch(false) == 0);
    CHECK(batch(true) == 0);
    CHECK(stop_before_sync(1, false) == 0);
    CHECK(stop_before_sync(4, true) == 0);
    CHECK(stop_transaction() == 0);
    puts("CAN1 ACK-gated sync, zero-speed preemption, scales, encoder pose, RPM, timeout passed");
    return 0;
}
