#include "app.h"
#include "platform.h"
#include "base_bus.h"
#include "wit_imu.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { RUN_MS = 3000, YAW_MAX_AGE_MS = 300, DEBOUNCE_MS = 25 };
typedef enum { IDLE, CHECK_WHEELS, DRIVE, BRAKE, HOLD, STOP } Phase;
static const char *const phase_name[] = {"IDLE", "CHECK", "DRIVE", "BRAKE", "HOLD", "STOP"};
static const float hold_engage_deg = .6f, hold_release_deg = .3f;
static BaseBus bus;
static wit_imu_t imu;
static Phase phase;
static uint16_t speed_field;
static uint8_t acceleration;
static uint32_t phase_ms, last_report, key_since;
static bool key_raw, key_armed, key_seen;
static float heading, peak_error;
static bool correcting_at_rest;
static char line[32];
static unsigned used;
static bool overflow;

void app_init(void) {
    BaseConfig c = base_default_config();
    NavConfig n = nav_default_config();
    speed_field = 200;
    acceleration = 100;
    c.wire_limit = 240;
    c.emm_accel = acceleration;
    base_init(&bus, &c, &n);
    wit_imu_init(&imu);
    phase = IDLE;
    key_seen = key_armed = overflow = false;
    used = 0;
    heading = peak_error = 0;
    last_report = 0;
    platform_uart_write("IMU=USART6 PC7; console=UART5; K0=start/stop, K1=stop; LED0=yaw ready; speed 200; acc 100\r\n");
}

void app_imu_byte(uint8_t byte, uint32_t received_ms) {
    wit_imu_feed(&imu, byte, received_ms);
}
void app_can_rx(const mc_frame_t *f, uint32_t now) {
    base_rx(&bus, f, true, false, now);
}
static void stop_now(const char *message) {
    if (phase == IDLE || phase == STOP) return;
    platform_uart_write(message);
    base_stop(&bus);
    phase = STOP;
}
static void on_press(uint32_t now) {
    if (phase != IDLE) {
        stop_now("K0 STOP\r\n");
        return;
    }
    if (!wit_imu_yaw_fresh(&imu, now, YAW_MAX_AGE_MS)) {
        platform_uart_write("NO YAW on USART6 RX (PC7); press K0 again after yaw arrives\r\n");
        return;
    }
    if (bus.mode == BASE_FAULT && bus.stop_confirmed) {
        BaseConfig c = bus.c;
        NavConfig n = bus.nav;
        base_init(&bus, &c, &n);
    }
    bus.c.emm_accel = acceleration;
    bus.c.wire_limit = speed_field + (speed_field + 4) / 5;
    if (!base_start(&bus, 0)) return;
    heading = imu.sample.yaw_deg;
    peak_error = 0;
    phase = CHECK_WHEELS;
    phase_ms = now;
    platform_uart_write("K0: heading locked; checking CAN1 IDs 1-4\r\n");
}
static void poll_key(uint32_t now, bool pressed) {
    if (!key_seen || pressed != key_raw) {
        key_seen = true;
        key_raw = pressed;
        key_since = now;
        return;
    }
    if (now - key_since < DEBOUNCE_MS) return;
    if (!pressed) key_armed = true;
    else if (key_armed) {
        key_armed = false;
        on_press(now);
    }
}
static void report(uint32_t now) {
    char s[176];
    int error_cdeg = (int)(100 * wit_imu_wrap_deg(heading - imu.sample.yaw_deg));
    snprintf(s, sizeof s, "%s imu=%d port=USART6 console=UART5 yaw_cdeg=%d err_cdeg=%d peak_cdeg=%d speed=%u acc=%u rpm[1,2,3,4]=%d,%d,%d,%d\r\n",
        phase_name[phase], wit_imu_yaw_fresh(&imu, now, YAW_MAX_AGE_MS),
        (int)(100 * imu.sample.yaw_deg), error_cdeg, (int)(100 * peak_error),
        (unsigned)speed_field, (unsigned)acceleration, (int)bus.speed_rpm[0], (int)bus.speed_rpm[2],
        (int)bus.speed_rpm[1], (int)bus.speed_rpm[3]);
    platform_uart_write(s);
}
void app_console_byte(uint8_t byte, uint32_t now) {
    if (byte != '\r' && byte != '\n') {
        if (byte < 32 || byte > 126 || used == sizeof line - 1) overflow = true;
        else line[used++] = (char)byte;
        return;
    }
    line[used] = 0;
    if (overflow) platform_uart_write("Invalid command\r\n");
    else if (!strcmp(line, "stop")) stop_now("Serial STOP\r\n");
    else if (!strcmp(line, "status")) report(now);
    else if (used) {
        bool speed = !strncmp(line, "speed ", 6);
        bool acc = !strncmp(line, "acc ", 4);
        const char *arg = line + (speed ? 6 : acc ? 4 : 0);
        char *end;
        long v = strtol(arg, &end, 10);
        if (phase == IDLE && *arg >= '0' && *arg <= '9' && !*end &&
            ((speed && v >= 1 && v <= 500) || (acc && v >= 0 && v <= 255))) {
            if (speed) speed_field = (uint16_t)v;
            else acceleration = (uint8_t)v;
            report(now);
        } else platform_uart_write("Idle commands: speed 1..500, acc 0..255; status, stop\r\n");
    }
    used = 0;
    overflow = false;
}
/* Keep the yaw correction independent of the forward command, including at zero. */
static float yaw_command(float error, float rate) {
    float turn, limit;
    if (phase == DRIVE) {
        turn = speed_field * (.035f * error - .006f * rate);
        limit = .20f * speed_field;
    } else {
        if (fabsf(error) >= hold_engage_deg)
            correcting_at_rest = true;
        else if (fabsf(error) <= hold_release_deg && fabsf(rate) <= 2.f)
            correcting_at_rest = false;
        if (!correcting_at_rest) return 0;
        turn = 5.f * error - .8f * rate;
        limit = speed_field < 18 ? speed_field : 18.f; /* Emm speed field units */
    }
    if (turn > limit) return limit;
    if (turn < -limit) return -limit;
    return turn;
}

void app_tick(uint32_t now, bool k0_pressed, bool k1_pressed) {
    NavInput in = {0};
    float wheels[4] = {0};
    in.now_ms = now;
    in.yaw_ok = wit_imu_yaw_fresh(&imu, now, YAW_MAX_AGE_MS) != 0;
    if (k1_pressed) {
        /* Stop wins even when both keys are held. Require a fresh K0 press. */
        key_armed = false;
        key_seen = false;
        stop_now("K1 STOP\r\n");
    } else poll_key(now, k0_pressed);
    float error = wit_imu_wrap_deg(heading - imu.sample.yaw_deg);
    base_nav_feedback(&bus, &in, -error);
    if (phase != IDLE && phase != STOP) {
        if (bus.fault) stop_now("CAN fault; check ID, baud and command ACKs\r\n");
        else if (!in.yaw_ok) stop_now("Yaw timeout\r\n");
    }
    if (phase == CHECK_WHEELS) {
        if (in.odom_ok) {
            phase = DRIVE;
            phase_ms = now;
            platform_uart_write("DRIVE\r\n");
        } else if (now - phase_ms >= 1000) stop_now("No complete wheel feedback\r\n");
    }
    if (phase == DRIVE && now - phase_ms >= RUN_MS) {
        phase = BRAKE;
        phase_ms = now;
        correcting_at_rest = true;
    }
    if ((phase == DRIVE || phase == BRAKE || phase == HOLD) && !in.odom_ok)
        stop_now("Wheel feedback stale\r\n");
    if (phase == DRIVE || phase == BRAKE || phase == HOLD) {
        float rate = wit_imu_gyro_fresh(&imu, now, YAW_MAX_AGE_MS) ? imu.sample.gyro_z_dps : 0;
        float turn = yaw_command(error, rate);
        float forward = phase == DRIVE ? speed_field : 0;
        wheels[NAV_FL] = wheels[NAV_RL] = forward - turn;
        wheels[NAV_FR] = wheels[NAV_RR] = forward + turn;
        base_command_raw(&bus, wheels, now);
        if (fabsf(error) > peak_error) peak_error = fabsf(error);
    }
    if (phase == BRAKE) {
        bool settled = !correcting_at_rest && !bus.sync_zero;
        for (int i = 0; i < 4; ++i)
            settled = settled && (uint32_t)(now - bus.speed_ms[i]) < (uint32_t)(now - phase_ms)
                              && fabsf(bus.speed_rpm[i]) <= 1;
        if (settled) {
            phase = HOLD;
            platform_uart_write("HOLD: heading lock active; K0/K1 or stop to release\r\n");
        }
    }
    base_poll(&bus, now, platform_can_send, NULL);
    if (phase == STOP && bus.stop_confirmed) {
        phase = IDLE;
        platform_uart_write("Stopped: four zero-speed replies verified. K0 for next run\r\n");
        report(now);
    }
    if (phase != IDLE && now - last_report >= 250) {
        last_report = now;
        report(now);
    }
    platform_ready_led(phase == IDLE && in.yaw_ok && !k1_pressed);
}
