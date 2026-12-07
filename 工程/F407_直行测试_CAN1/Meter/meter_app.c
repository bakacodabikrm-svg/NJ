#include "app.h"
#include "base_bus.h"
#include "platform.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Emm actual multiturn position (0x36), four direct-drive 75 mm wheels. */
static const float mm_per_count = 75.f * 3.14159265f / 65536.f;
static const float target_mm = 1000.f, settle_mm = 0.8f, final_tol_mm = 2.f;
enum { MAX_FIELD = 40, RAMP_MS = 1000, RUN_TIMEOUT_MS = 180000 };
typedef enum { READY, CHECK, RUN, STOPPING, FINAL_READ, DONE, ABORTED } Phase;
static const char *const names[] = {"READY","CHECK","RUN","STOPPING","FINAL_READ","DONE","ABORTED"};
static Phase phase;
static BaseBus bus;
static int64_t origin[4], final_counts[4];
static float distance[4];
static bool have_origin, settling, key_seen, key_down, key_armed, final_pending;
static unsigned final_wheel, used;
static uint32_t start_ms, settle_since, report_ms, key_ms, read_ms;
static const char *reason;
static char command[12];

static int round_mm(float x) { return (int)(x + (x < 0 ? -0.5f : 0.5f)); }

static float average(void) {
    return (distance[0] + distance[1] + distance[2] + distance[3]) * .25f;
}

static void report(void) {
    char msg[145];
    if (have_origin) {
        snprintf(msg, sizeof msg, "METER %s %s mm=%d ID1=%d ID2=%d ID3=%d ID4=%d\r\n",
                 names[phase], reason, round_mm(average()), round_mm(distance[NAV_FL]),
                 round_mm(distance[NAV_RL]), round_mm(distance[NAV_FR]), round_mm(distance[NAV_RR]));
    } else {
        snprintf(msg, sizeof msg, "METER %s %s; no baseline\r\n", names[phase], reason);
    }
    platform_uart_write(msg);
}

void app_init(void) {
    BaseConfig c = base_default_config();
    NavConfig n = nav_default_config();
    c.wire_limit = MAX_FIELD;
    c.emm_accel = 100;
    base_init(&bus, &c, &n);
    phase = READY;
    reason = "";
    key_seen = key_down = key_armed = have_origin = settling = final_pending = false;
    used = 0;
    platform_uart_write("METER READY 1000 mm; K0=start/stop K1=stop; UART5 115200; encoder only\r\n");
}

void app_imu_byte(uint8_t byte, uint32_t now) { (void)byte; (void)now; }

static void update_distances(const int64_t counts[4]) {
    for (unsigned i = 0; i < 4; ++i)
        distance[i] = (float)(counts[i] - origin[i]) * mm_per_count;
}

void app_can_rx(const mc_frame_t *f, uint32_t now) {
    if (phase == FINAL_READ) {
        mc_reply_t r;
        if (final_pending && now - read_ms < bus.c.reply_ms && mc_parse_reply(f, &r) &&
            r.kind == MC_REPLY_POSITION && r.id == bus.c.id[final_wheel]) {
            final_counts[final_wheel] = r.position * bus.c.sign[final_wheel];
            ++final_wheel;
            final_pending = false;
        }
    } else {
        base_rx(&bus, f, true, false, now);
    }
}

/* Re-read all four positions after the drive has acknowledged stop and all four
   speeds have reached zero. A partial final sample never replaces a complete one. */
static void read_final(uint32_t now) {
    if (final_wheel == 4) {
        update_distances(final_counts);
        bool on_target = true;
        for (unsigned i = 0; i < 4; ++i)
            if (fabsf(distance[i] - target_mm) > final_tol_mm) on_target = false;
        if (!*reason && !on_target) reason = "outside encoder tolerance";
        phase = *reason ? ABORTED : DONE;
        report();
    } else if (!final_pending) {
        mc_frame_t f;
        mc_read(&f, bus.c.id[final_wheel], 0x36);
        final_pending = platform_can_send(NULL, &f);
        read_ms = now;
        if (final_pending) return;
        phase = ABORTED;
        reason = "final query failed; last moving sample";
        report();
    } else if (now - read_ms >= bus.c.reply_ms) {
        phase = ABORTED;
        reason = "final read timeout; last moving sample";
        report();
    }
}

static void stop(const char *cause) {
    if (phase != RUN && phase != CHECK) return;
    reason = cause;
    phase = STOPPING;
    base_stop(&bus);
    report();
}

static void press(uint32_t now) {
    if (phase == CHECK || phase == RUN) { stop("K0"); return; }
    if (phase == STOPPING || phase == FINAL_READ) return;
    if (bus.mode == BASE_FAULT && bus.stop_confirmed) {
        BaseConfig c = bus.c;
        NavConfig n = bus.nav;
        base_init(&bus, &c, &n);
    }
    if (!base_start(&bus, 0)) return;
    have_origin = settling = false;
    reason = "";
    start_ms = report_ms = now;
    phase = CHECK;
    report();
}

static void poll_key(uint32_t now, bool down) {
    if (!key_seen || down != key_down) {
        key_seen = true;
        key_down = down;
        key_ms = now;
    } else if (now - key_ms >= 25) {
        if (!down) key_armed = true;
        else if (key_armed) {
            key_armed = false;
            press(now);
        }
    }
}

void app_console_byte(uint8_t byte, uint32_t now) {
    (void)now;
    if (byte == '\r' || byte == '\n') {
        if (used < sizeof command) {
            command[used] = 0;
            if (!strcmp(command, "status")) report();
            if (!strcmp(command, "stop")) stop("serial");
        }
        used = 0;
    } else if (used < sizeof command) command[used++] = (char)byte;
}

static float clamp(float x, float low, float high) {
    return x < low ? low : x > high ? high : x;
}

static bool wheels_still(void) {
    for (unsigned i = 0; i < 4; ++i)
        if (bus.speed_rpm[i] != 0) return false;
    return true;
}

static void drive(uint32_t now) {
    if (now - bus.sample_ms > bus.c.fresh_ms) { stop("encoder timeout"); return; }
    if (now - start_ms > RUN_TIMEOUT_MS) { stop("travel timeout"); return; }
    if (bus.pos_mask != 15) return;
    bus.pos_mask = 0;
    update_distances(bus.snapshot);
    float avg = average(), goal[4];
    float ramp = clamp(MAX_FIELD * ((now - start_ms) / (float)RAMP_MS), 1, MAX_FIELD);
    bool inside = true;
    for (unsigned i = 0; i < 4; ++i) {
        float error = target_mm - distance[i];
        goal[i] = 0;
        if (fabsf(error) <= settle_mm) continue;
        inside = false;
        /* Match wheel travel when cruising. Each wheel tapers on its OWN
           remaining distance, so an early wheel waits at its target. */
        float magnitude = clamp(.45f * fabsf(error), 1.f, MAX_FIELD);
        if (error > 25.f) magnitude += clamp(.7f * (avg - distance[i]), -8.f, 8.f);
        goal[i] = (error > 0 ? 1.f : -1.f) * clamp(magnitude, 1.f, ramp);
    }
    base_command_raw(&bus, goal, now);
    if (inside && wheels_still()) {
        if (!settling) { settling = true; settle_since = now; }
        if (now - settle_since >= 160) stop("");
    } else settling = false;
}

void app_tick(uint32_t now, bool k0, bool k1) {
    if (k1) {
        key_armed = key_seen = false;
        stop("K1");
    } else poll_key(now, k0);
    if (bus.fault) stop("CAN fault");
    if (phase == CHECK) {
        if (bus.pos_mask == 15 && bus.speed_mask == 15 && wheels_still()) {
            memcpy(origin, bus.snapshot, sizeof origin);
            update_distances(origin);
            have_origin = true;
            bus.pos_mask = 0;
            phase = RUN;
            start_ms = now;
            report();
        } else if (now - start_ms >= 1200) stop("waiting for four stationary wheels");
    } else if (phase == RUN) drive(now);
    if (phase == STOPPING && bus.stop_confirmed) {
        if (bus.fault && !*reason) reason = "CAN fault";
        if (have_origin) {
            final_wheel = 0;
            final_pending = false;
            phase = FINAL_READ;
        } else {
            phase = ABORTED;
            report();
        }
    }
    if (phase == FINAL_READ) read_final(now);
    else base_poll(&bus, now, platform_can_send, NULL);
    if ((phase == RUN || phase == STOPPING) && now - report_ms >= 1000) {
        report_ms = now;
        report();
    }
    platform_ready_led(phase == READY || phase == DONE || phase == ABORTED);
}
