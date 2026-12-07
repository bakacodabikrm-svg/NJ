#include "app.h"
#include "base_bus.h"
#include "platform.h"
#include "rows_laser.h"
#include "wit_imu.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Map x follows the furrows, map y increases across consecutive furrows.
   The vehicle IMU, range drivers and wheel mixer always use physical axes. */
typedef enum { IDLE, CHECK, ACTIVE, STOPPING, FINISHED, INTERRUPTED } RunState;
static const char *const state_names[] = {"READY","CHECK","RUN","STOPPING","DONE","STOPPED"};
static const char *const phases[] = {"IDLE","ENTRY","LANE","CHANGE","RETURN_SIDE","RETURN_ROW","EXIT","DONE"};
enum { YAW_MAX_MS = 300, MAX_WHEEL_FIELD = 40 };
static BaseBus bus;
static Nav planner;
static NavConfig field, body;
static wit_imu_t imu;
static RunState state;
static NavOutput motion;
static unsigned lane_goal, completed, used;
static bool from_parking, along_right, key_seen, key_down, key_armed, success;
static uint32_t key_since, check_since, last_control, last_report;
static uint32_t corrected_front_ms, corrected_rear_ms;
static float heading;
static const char *reason;
static char line[30];

static void set_layout(void) {
    field = body;
    if (along_right) {
        field.body_length = body.body_width;
        field.body_width = body.body_length;
    }
    const unsigned maps[2][4] = {
        { NAV_FRONT, NAV_REAR, NAV_RIGHT, NAV_LEFT }, /* row ahead, next on right */
        { NAV_RIGHT, NAV_LEFT, NAV_FRONT, NAV_REAR }  /* row right, next ahead */
    };
    for (unsigned i = 0; i < 4; i++)
        field.sensor_offset[i] = body.sensor_offset[maps[along_right][i]];
}

void app_init(void) {
    body = nav_default_config();
    body.cruise = 140;       /* mm/s; one-metre test used at most 40 wire units */
    body.shift_speed = 95;
    body.open_speed = 55;    /* surveyed open headland with weak optical returns */
    body.accel = 140;
    body.brake = 300;
    body.max_rpm = MAX_WHEEL_FIELD;
    body.range_age_ms = 200;
    along_right = from_parking = true;
    set_layout();
    BaseConfig can = base_default_config();
    can.wire_limit = MAX_WHEEL_FIELD;
    can.emm_accel = 100;
    base_init(&bus, &can, &body);
    nav_init(&planner);
    wit_imu_init(&imu);
    rows_laser_init();
    state = IDLE;
    lane_goal = 3;
    completed = used = 0;
    key_seen = key_down = key_armed = success = false;
    last_control = last_report = 0;
    reason = "";
    memset(&motion, 0, sizeof motion);
    platform_uart_write("ROWS READY | K0 start/stop; K1 stop; UART5: status, lanes 1..7, start bay/entry, layout sideways/forward\r\n");
}

void app_imu_byte(uint8_t byte, uint32_t now) { wit_imu_feed(&imu, byte, now); }
void app_can_rx(const mc_frame_t *frame, uint32_t now) { base_rx(&bus, frame, true, false, now); }

static void report(uint32_t now) {
    char msg[210];
    NavRange sensor[4];
    rows_laser_snapshot(sensor);
    int mm[4];
    for (unsigned i = 0; i < 4; ++i)
        mm[i] = sensor[i].kind == NAV_HIT && now - sensor[i].stamp_ms <= body.range_age_ms
                  ? (int)sensor[i].mm : -1;
    snprintf(msg,sizeof msg,
        "ROWS %s %s lane=%u/%u complete=%u phase=%s map_mm=%d,%d blocked=%d gyro=%d F/B/L/R_mm=%d,%d,%d,%d weak=0x%X %s %s\r\n",
        state_names[state],reason,(unsigned)planner.lane+1,lane_goal,completed,
        phases[planner.phase],(int)motion.x_mm,(int)motion.y_mm,(int)motion.blocked,
        wit_imu_yaw_fresh(&imu,now,YAW_MAX_MS),mm[0],mm[1],mm[2],mm[3],(unsigned)rows_laser_weak_mask(),
        from_parking ? "bay" : "entry",along_right ? "sideways" : "forward");
    platform_uart_write(msg);
}

static void stop_run(const char *why, bool finished) {
    if (state != ACTIVE && state != CHECK) return;
    reason = why;
    success = finished;
    state = STOPPING;
    base_stop(&bus);
}

static void press(uint32_t now) {
    if (state == ACTIVE || state == CHECK) { stop_run("K0",false); return; }
    if (state == STOPPING) return;
    if (!wit_imu_yaw_fresh(&imu,now,YAW_MAX_MS)) {
        platform_uart_write("ROWS: waiting for USART6 yaw; release K0 and retry\r\n");
        return;
    }
    if (bus.mode == BASE_FAULT && bus.stop_confirmed) {
        BaseConfig c = bus.c;
        base_init(&bus,&c,&body);
    }
    if (!base_start(&bus,0)) return;
    bus.od.x_mm = bus.od.y_mm = 0; /* body-frame displacement from this launch */
    heading = imu.sample.yaw_deg;
    nav_start(&planner,&field,0);
    if (!from_parking) planner.phase = NAV_ROW;
    state = CHECK;
    check_since = now;
    corrected_front_ms = corrected_rear_ms = now;
    completed = 0;
    success = false;
    reason = "";
    memset(&motion,0,sizeof motion);
    report(now);
}

static void poll_key(uint32_t now, bool k0, bool k1) {
    if (k1) {
        key_seen = key_armed = false;
        stop_run("K1",false);
    } else if (!key_seen || k0 != key_down) {
        key_seen = true;
        key_down = k0;
        key_since = now;
    } else if (now - key_since >= 25) {
        if (!k0) key_armed = true;
        else if (key_armed) { key_armed = false; press(now); }
    }
}

void app_console_byte(uint8_t byte, uint32_t now) {
    if (byte != '\r' && byte != '\n') {
        if (used < sizeof line) line[used++] = (char)byte;
        return;
    }
    if (used && used < sizeof line) {
        line[used] = 0;
        if (!strcmp(line,"stop")) stop_run("UART",false);
        else if (!strcmp(line,"status")) report(now);
        else if (state == IDLE || state == FINISHED || state == INTERRUPTED) {
            if (used == 7 && !strncmp(line,"lanes ",6) && line[6] >= '1' && line[6] <= '7')
                lane_goal = (unsigned)(line[6]-'0');
            else if (!strcmp(line,"start entry")) from_parking = false;
            else if (!strcmp(line,"start bay")) from_parking = true;
            else if (!strcmp(line,"layout sideways")) along_right = true;
            else if (!strcmp(line,"layout forward")) along_right = false;
            else { platform_uart_write("Unknown setting\r\n"); used = 0; return; }
            set_layout();
            report(now);
        }
    }
    used = 0;
}

static unsigned get_ranges(NavInput *in, uint32_t now) {
    NavRange p[4];
    rows_laser_snapshot(p);
    uint8_t weak = rows_laser_weak_mask();
    unsigned live = 0;
    for (unsigned i = 0; i < 4; ++i) {
        if (now - p[i].stamp_ms > field.range_age_ms) p[i].kind = NAV_UNKNOWN;
        else if (p[i].kind == NAV_UNKNOWN && (weak & (1U << i))) p[i].kind = NAV_NO_RETURN;
        if (p[i].kind != NAV_UNKNOWN) ++live;
    }
    in->range[NAV_FRONT] = p[along_right ? NAV_RIGHT : NAV_FRONT];
    in->range[NAV_REAR]  = p[along_right ? NAV_LEFT : NAV_REAR];
    in->range[NAV_LEFT]  = p[along_right ? NAV_FRONT : NAV_RIGHT];
    in->range[NAV_RIGHT] = p[along_right ? NAV_REAR : NAV_LEFT];
    return live;
}

/* When both rays along a furrow see the end walls, their distances plus the
   two sensor offsets span the known field length. This independent check lets
   the lasers correct roller slip in the middle of a long traverse. */
static void correct_from_end_walls(const NavInput *in) {
    const NavRange *front = &in->range[NAV_FRONT], *rear = &in->range[NAV_REAR];
    if (planner.phase != NAV_ROW || fabsf(in->yaw_deg) > 4 ||
        front->kind != NAV_HIT || rear->kind != NAV_HIT ||
        front->stamp_ms == corrected_front_ms || rear->stamp_ms == corrected_rear_ms) return;
    corrected_front_ms = front->stamp_ms;
    corrected_rear_ms = rear->stamp_ms;
    uint32_t age_f = in->now_ms - front->stamp_ms, age_r = in->now_ms - rear->stamp_ms;
    if ((age_f > age_r ? age_f-age_r : age_r-age_f) > 100) return;
    float projection = (float)cos(in->yaw_deg * .01745329252f);
    /* Align asynchronous measurements to the encoder group's timestamp. */
    float from_front = field.field_x - (field.sensor_offset[NAV_FRONT]+front->mm)*projection
        + in->vx_mm_s * ((float)age_f-(float)in->odom_age_ms)*.001f;
    float from_rear = (field.sensor_offset[NAV_REAR]+rear->mm)*projection
        + in->vx_mm_s * ((float)age_r-(float)in->odom_age_ms)*.001f;
    if (fabsf(from_front-from_rear) > 55) return;
    float error = (from_front+from_rear)*.5f - (in->x_mm+planner.ox);
    if (fabsf(error) > 220) return;
    float step = error*.25f;
    planner.ox += step > 4 ? 4 : step < -4 ? -4 : step;
}

static void control(uint32_t now) {
    NavInput in = {0};
    in.now_ms = now;
    in.yaw_ok = wit_imu_yaw_fresh(&imu,now,YAW_MAX_MS);
    float yaw = wit_imu_wrap_deg(imu.sample.yaw_deg-heading);
    float rate = wit_imu_gyro_fresh(&imu,now,YAW_MAX_MS) ? imu.sample.gyro_z_dps : 0;
    base_nav_feedback(&bus,&in,yaw);
    unsigned live = get_ranges(&in,now);
    if (!in.yaw_ok || bus.fault) { stop_run(bus.fault ? "CAN" : "GYRO",false); return; }
    if (state == CHECK) {
        if (in.odom_ok && live == 4 && in.peak_wheel_mm_s < 2) {
            state = ACTIVE;
            platform_uart_write("ROWS RUN\r\n");
        } else if (now - check_since >= 2500) {
            stop_run(live < 4 ? "CHECK LASERS" : "CHECK WHEELS",false);
        }
        return;
    }
    if (!in.odom_ok) { stop_run("ENCODERS",false); return; }
    float forward = in.x_mm, left = in.y_mm, vf = in.vx_mm_s, vl = in.vy_mm_s;
    float x0 = field.lane_width * .5f;
    float y0 = from_parking ? -field.park_depth * .5f : field.lane_width * .5f;
    in.x_mm = x0 + (along_right ? -left : forward);
    in.y_mm = y0 + (along_right ? forward : -left);
    in.vx_mm_s = along_right ? -vl : vf;
    in.vy_mm_s = along_right ? vf : -vl;
    in.yaw_deg = along_right ? yaw : -yaw;
    in.yaw_rate_dps = along_right ? rate : -rate;
    if (!along_right) in.odom_field_yaw_deg = -in.odom_field_yaw_deg;
    correct_from_end_walls(&in);
    NavPhase previous = planner.phase;
    nav_step(&planner,&field,&in,false,true,&motion);
    if (previous == NAV_ROW && planner.phase != NAV_ROW) {
        ++completed;
        if (completed >= lane_goal) {
            planner.phase = NAV_DONE;
            stop_run("",true);
            return;
        }
    }
    if (previous != planner.phase) report(now);
    float wire[4];
    nav_mix(&body,along_right ? motion.vy_mm_s : motion.vx_mm_s,
            along_right ? -motion.vx_mm_s : -motion.vy_mm_s,
            along_right ? motion.omega_dps : -motion.omega_dps,wire);
    base_command_raw(&bus,wire,now);
}

void app_tick(uint32_t now, bool k0, bool k1) {
    poll_key(now,k0,k1);
    rows_laser_poll(now);
    if ((state == CHECK || state == ACTIVE) && now-last_control >= 10) {
        last_control = now;
        control(now);
    }
    base_poll(&bus,now,platform_can_send,NULL);
    if (state == STOPPING && bus.stop_confirmed) {
        state = success && !bus.fault ? FINISHED : INTERRUPTED;
        if (bus.fault && !*reason) reason = "CAN";
        report(now);
    }
    if ((state == ACTIVE || state == CHECK || state == STOPPING) && now-last_report >= 750) {
        last_report = now;
        report(now);
    }
    platform_ready_led((state == IDLE || state == FINISHED || state == INTERRUPTED) &&
                       wit_imu_yaw_fresh(&imu,now,YAW_MAX_MS));
}
