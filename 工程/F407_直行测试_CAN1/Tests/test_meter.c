#include "app.h"
#include "platform.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t now;
static int factor, missed_id, mask, starts, done, aborted, nonzero_batches, final_reads, stop_mask;
static double pos[5], rpm[5], initial[5];
static int active[5], staged[5], display[5];
static bool pending, k1, drop_final;
static mc_frame_t reply;
static char last[160];
void platform_ready_led(bool on) { (void)on; }
void platform_uart_write(const char *s) {
    if (!strncmp(s, "METER RUN ", 10) && strstr(s, "mm=0 ID1=0")) ++starts;
    if (!strncmp(s, "METER DONE ", 11)) ++done;
    if (!strncmp(s, "METER ABORTED ", 14)) ++aborted;
    if (strstr(s, "mm=")) {
        for (int i = 1; i <= 4; ++i) {
            char key[] = "ID0=";
            key[2] += (char)i;
            const char *p = strstr(s, key);
            assert(p);
            display[i] = atoi(p + 4);
        }
    }
    snprintf(last, sizeof last, "%s", s);
}

bool platform_can_send(void *ctx, const mc_frame_t *f) {
    unsigned id = f->id >> 8, op = f->data[0];
    (void)ctx;
    assert(!pending && !(f->id & 255) && f->data[f->dlc-1] == 0x6b);
    if (op == 0xff) {
        assert(!id && mask == 30);
        memcpy(active, staged, sizeof active);
        mask = 0;
        if (active[1] || active[2] || active[3] || active[4]) ++nonzero_batches;
        return true;
    }
    assert(id >= 1 && id <= 4);
    if ((int)id == missed_id) return true;
    memset(&reply, 0, sizeof reply);
    reply.id = f->id;
    reply.dlc = 3;
    reply.data[0] = (uint8_t)op;
    reply.data[1] = 2;
    switch (op) {
    case 0xf3: stop_mask &= ~(1 << id); break;
    case 0xf6:
        assert(f->dlc == 7 && f->data[5] == 1 && f->data[4] == 100);
        staged[id] = ((f->data[2] << 8) | f->data[3]) * (f->data[1] ? -1 : 1);
        assert(abs(staged[id]) <= 40);
        mask |= 1 << id;
        break;
    case 0xfe: stop_mask |= 1 << id; active[id] = staged[id] = 0; mask = 0; break;
    case 0x3a: reply.data[1] = 1; break;
    case 0x35: {
        unsigned speed = (unsigned)(fabs(rpm[id]) + .5);
        reply.dlc = 5;
        reply.data[1] = rpm[id] < 0;
        reply.data[2] = (uint8_t)(speed >> 8);
        reply.data[3] = (uint8_t)speed;
        break;
    }
    case 0x36: {
        uint32_t value = (uint32_t)(fabs(pos[id]) * 65536);
        if (stop_mask == 30) {
            ++final_reads;
            if (drop_final && id == 4) return true;
        }
        reply.dlc = 7;
        reply.data[1] = pos[id] < 0;
        for (unsigned j = 0; j < 4; ++j) reply.data[5-j] = (uint8_t)(value >> (8*j));
        break;
    }
    default: assert(0);
    }
    reply.data[reply.dlc-1] = 0x6b;
    pending = true;
    return true;
}

static void tick(bool k0) {
    for (int id = 1; id <= 4; ++id) {
        /* Include inertia and one slow wheel; right motor shafts run backwards. */
        double setpoint = active[id] * (id == 2 ? .88 : 1.) / factor;
        rpm[id] += (setpoint - rpm[id]) / (id == 3 ? 100. : 55.);
        pos[id] += rpm[id] / 60000.;
    }
    if (pending) { pending = false; app_can_rx(&reply, now); }
    app_tick(now++, k0, k1);
}
static void advance(unsigned ticks, bool k0) { while (ticks--) tick(k0); }
static void reset(int scale) {
    factor = scale;
    now = missed_id = mask = starts = done = aborted = nonzero_batches = final_reads = stop_mask = 0;
    pending = k1 = drop_final = false;
    memset(active, 0, sizeof active);
    memset(staged, 0, sizeof staged);
    memset(rpm, 0, sizeof rpm);
    for (int i = 1; i <= 4; ++i) pos[i] = i * 12.5 - 49.;
    app_init();
}
static void measure_run(void) {
    int before = done, reads = final_reads;
    memcpy(initial, pos, sizeof initial);
    advance(40, false); advance(80, true);
    uint32_t from = now;
    while (done == before && !aborted && now - from < 180500) tick(false);
    assert(done == before + 1 && !aborted && final_reads == reads + 4);
    for (int i = 1; i <= 4; ++i) {
        double mm = (pos[i] - initial[i]) * 235.619449 * (i < 3 ? 1 : -1);
        assert(fabs(mm - 1000.) <= 2. && fabs(mm - display[i]) < .6);
        assert(!active[i]);
    }
    printf("PASS scale=%d time=%u ms %s", factor, (unsigned)(now - from), last);
}
int main(void) {
    reset(1);
    advance(200, true);
    assert(!nonzero_batches && !starts);
    measure_run();
    measure_run();
    reset(10);
    measure_run();
    reset(1);
    advance(40, false); advance(1300, true);
    assert(active[1] > 0 && active[2] > 0 && active[3] < 0 && active[4] < 0);
    k1 = true; advance(600, true);
    assert(aborted == 1 && !done && final_reads == 4 && display[1] > 0 && display[1] < 400);
    k1 = false; advance(80, true);
    assert(aborted == 1 && !active[1]);
    reset(1);
    advance(40, false); advance(650, true); advance(50, false); advance(900, true);
    assert(aborted == 1 && strstr(last,"K0") && !done);
    reset(1); missed_id = 4;
    advance(40, false); advance(1200, true);
    assert(!nonzero_batches && !done);
    reset(1); drop_final = true;
    advance(40, false); advance(18000, true);
    assert(!done && aborted == 1 && strstr(last,"final read timeout"));
    puts("PASS K0/K1, ID signs, independent encoder targets, incomplete feedback and final-read timeout.");
    return 0;
}
