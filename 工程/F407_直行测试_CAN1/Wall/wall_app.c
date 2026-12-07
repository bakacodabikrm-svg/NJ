#include "app.h"
#include "base_bus.h"
#include "platform.h"
#include "rows_laser.h"
#include "wit_imu.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Field +X is the heading captured on K0, +Y is left. Distances in mm. */
enum { MAX_WHEEL_FIELD=700, FORWARD_MM_S=600, RIGHT_MM_S=360, BACK_MM_S=160,
       APPROACH_MM_S=65, FRONT_APPROACH_MM=610, RIGHT_APPROACH_MM=350,
       WALL_GAP_MM=75, STOP_LEAD_MM=25, BACK_DISTANCE_MM=100 };
#define WALL_FW "WALL11"
static const float forward_accel=850.f, planned_braking=800.f, response_s=.52f;
enum { PERIOD_MS=10, MAX_RANGE_AGE_MS=200, YAW_MAX_MS=300 };
typedef enum { READY, CHECK, TRACK, STOPPING, DONE, STOPPED } WallState;
typedef enum { FORWARD, RIGHT, BACK } Leg;
static const char *const legs[]={"FORWARD","RIGHT","BACK"};
static Leg leg;
typedef enum { CRUISE, APPROACH, BRAKE } ApproachState;
static ApproachState approach;
static uint32_t range_stamp, brake_ms;
static unsigned approach_hits, stop_hits;
static float leg_origin, back_mm;
static BaseBus bus;
static wit_imu_t imu;
static WallState state;
static const char *const states[]={"READY","CHECK","TRACK","STOPPING","DONE","STOPPED"};
static float yaw_ref, yaw_trim, cmd_speed, acceleration;
static unsigned used;
static bool yaw_ref_set, success, key_armed;
static uint8_t key_sample, key_stable;
static uint32_t key_ms, control_ms, report_ms;
static const char *reason;
static char line[16];
/* Eight seconds of control samples remain readable after K1 or automatic stop. */
enum { TRACE_COUNT=32 };
static struct TraceSample {
    uint32_t ms;
    const char *why;
    int16_t front,right,forward,side,rpm[4],yaw_error,back;
    Leg leg;
    char front_quality, right_quality, yaw_source;
    uint16_t byte_age, yaw_age, rate_age, frame_gap;
    uint16_t parse_lag, tick_gap, i2c_ms, can_ms;
    uint16_t pin_age;
    uint8_t rx_enable;
    uint32_t polled_bytes;
    uint32_t overruns, line_errors, queue_drops, checksum_errors;
} trace[TRACE_COUNT];
static unsigned trace_next, trace_used, trace_pending;
static uint32_t trace_ms, trace_tx_ms;
static float heading_deg;
static char heading_source;
static uint32_t peak_frame_gap_ms;

static float clamp(float x, float low, float high) {
    return x < low ? low : x > high ? high : x;
}
static float slew(float from, float to, float step) {
    return from + clamp(to-from,-step,step);
}
static uint16_t short_ms(uint32_t ms) {
    return ms<UINT16_MAX ? (uint16_t)ms : UINT16_MAX;
}
/* An IRQ may have timestamped activity since app_tick captured now. */
static uint16_t irq_age_ms(uint32_t now,uint32_t stamp,bool seen) {
    if (!seen) return UINT16_MAX;
    return short_ms((int32_t)(now-stamp)<0 ? 0u : now-stamp);
}
/* Round both ends of a speed change. Cap the acceleration itself and how
   quickly it builds, then taper it as the command approaches the target. */
static float smooth_speed(float current,float goal,float *accel,float limit,float dt) {
    float error=goal-current;
    float desired=clamp(error/.13f,-limit,limit);
    *accel=slew(*accel,desired,limit*6.f*dt);
    float step=*accel*dt;
    if ((error>=0 && step>=error) || (error<=0 && step<=error)) {
        *accel=0;
        return goal;
    }
    return current+step;
}
static bool fresh_hit(const NavRange *r, uint32_t now) {
    return r->kind == NAV_HIT && r->mm > 0 && now-r->stamp_ms <= MAX_RANGE_AGE_MS;
}
static float forward_command(void) {
    return leg==BACK ? -cmd_speed : (leg==FORWARD ? cmd_speed : 0);
}
static float left_command(void) { return leg==RIGHT ? -cmd_speed : 0; }

static void begin_leg(Leg next,uint32_t now,float origin) {
    leg=next;
    leg_origin=origin;
    approach=CRUISE;
    range_stamp=now;
    approach_hits=stop_hits=0;
    cmd_speed=acceleration=0;
}
/* The range input has two discrete edges. Neither edge contains a distance,
   velocity or yaw setpoint. Each is latched until the next route leg. */
static void update_wall_state(uint32_t now) {
    if (approach==BRAKE) return;
    NavRange ranges[NAV_SENSOR_COUNT];
    rows_laser_snapshot(ranges);
    unsigned face=leg==FORWARD ? NAV_FRONT : NAV_RIGHT;
    const NavRange *r=&ranges[face];
    if ((int32_t)(r->stamp_ms-range_stamp)<=0) return;
    if (r->stamp_ms-range_stamp>MAX_RANGE_AGE_MS) approach_hits=stop_hits=0;
    range_stamp=r->stamp_ms;
    if (!fresh_hit(r,now)) {
        approach_hits=stop_hits=0;
        return;
    }
    unsigned entry=leg==FORWARD ? FRONT_APPROACH_MM : RIGHT_APPROACH_MM;
    if (r->mm<=WALL_GAP_MM+STOP_LEAD_MM) ++stop_hits;
    else stop_hits=0;
    if (stop_hits>=2) {
        approach=BRAKE;
        brake_ms=now;
    } else if (approach==CRUISE) {
        if (r->mm<=entry) ++approach_hits;
        else approach_hits=0;
        if (approach_hits>=2) approach=APPROACH;
    }
}
static void report(uint32_t now) {
    NavRange ranges[4];
    char msg[228];
    rows_laser_snapshot(ranges);
    int rf = fresh_hit(&ranges[NAV_FRONT],now) ? (int)ranges[NAV_FRONT].mm : -1;
    int rr=fresh_hit(&ranges[NAV_RIGHT],now) ? (int)ranges[NAV_RIGHT].mm : -1;
    bool running=state==TRACK || state==CHECK || state==STOPPING;
    char source=running ? heading_source :
        (yaw_ref_set && wit_imu_yaw_fresh(&imu,now,YAW_MAX_MS) ? 'G' : '-');
    float error=running ? -heading_deg : wit_imu_wrap_deg(yaw_ref-imu.sample.yaw_deg);
    snprintf(msg,sizeof msg,"WALL %s %s fw=" WALL_FW " leg=%s field_max=%u cruise_mm_s=%d front/right=%d/%d back_mm=%d cmd_fwd_mm_s=%d cmd_left_mm_s=%d rpm_ID1234=%d/%d/%d/%d yaw_err_cdeg=%d yaw_src=%c\r\n",
             states[state],reason,legs[leg],(unsigned)bus.c.wire_limit,FORWARD_MM_S,rf,rr,(int)back_mm,
             (int)forward_command(),(int)left_command(),(int)bus.speed_rpm[0],(int)bus.speed_rpm[2],
             (int)bus.speed_rpm[1],(int)bus.speed_rpm[3],
             source=='-' ? (int)INT16_MIN : (int)(100.f*error),source);
    platform_uart_write(msg);
}
static void stop_run(const char *why, bool complete) {
    if (state != CHECK && state != TRACK) return;
    reason=why;
    success=complete;
    state=STOPPING;
    cmd_speed=acceleration=0;
    base_stop(&bus);
}
static void zero_motion(uint32_t now) {
    const float zero[4]={0};
    cmd_speed=acceleration=0;
    base_command_raw(&bus,zero,now);
}
static char optical_quality(const NavRange *r,unsigned face,uint32_t now,uint8_t weak) {
    if (now-r->stamp_ms>MAX_RANGE_AGE_MS) return 'T';
    if (fresh_hit(r,now)) return 'H';
    return weak&(1u<<face) ? 'W' : 'I';
}
static void record_sample(uint32_t now) {
    NavRange r[4];
    rows_laser_snapshot(r);
    struct TraceSample *s=&trace[trace_next];
    s->ms=now; s->why=reason;
    s->front=fresh_hit(&r[NAV_FRONT],now) ? (int16_t)r[NAV_FRONT].mm : -1;
    uint8_t weak=rows_laser_weak_mask();
    s->front_quality=optical_quality(&r[NAV_FRONT],NAV_FRONT,now,weak);
    s->right_quality=optical_quality(&r[NAV_RIGHT],NAV_RIGHT,now,weak);
    s->right=fresh_hit(&r[NAV_RIGHT],now) ? (int16_t)r[NAV_RIGHT].mm : -1;
    s->leg=leg; s->back=(int16_t)back_mm;
    s->forward=(int16_t)forward_command(); s->side=(int16_t)left_command();
    s->yaw_source=heading_source;
    s->yaw_error=heading_source!='-' ? (int16_t)(-100.f*heading_deg) : INT16_MIN;
    GyroRxStats rx;
    platform_read_gyro_stats(&rx,true);
    s->byte_age=irq_age_ms(now,rx.last_ms,rx.bytes!=0);
    s->pin_age=irq_age_ms(now,rx.last_edge_ms,rx.edges!=0);
    s->rx_enable=rx.rx_enable;
    s->polled_bytes=rx.polled_bytes;
    s->yaw_age=imu.sample.yaw_valid ? short_ms(now-imu.sample.yaw_ms) : UINT16_MAX;
    s->rate_age=imu.sample.gyro_valid ? short_ms(now-imu.sample.gyro_ms) : UINT16_MAX;
    s->frame_gap=short_ms(peak_frame_gap_ms);
    peak_frame_gap_ms=0;
    s->overruns=rx.overruns;
    s->line_errors=rx.line_errors;
    s->queue_drops=rx.queue_drops;
    s->checksum_errors=imu.checksum_errors;
    s->parse_lag=short_ms(rx.parse_lag_ms);
    s->tick_gap=short_ms(rx.tick_gap_ms);
    s->i2c_ms=short_ms(rows_laser_take_peak_ms());
    s->can_ms=short_ms(rx.can_ms);
    for (unsigned i=0; i<4; ++i) s->rpm[bus.c.id[i]-1]=(int16_t)bus.speed_rpm[i];
    trace_next=(trace_next+1)%TRACE_COUNT;
    if (trace_used<TRACE_COUNT) ++trace_used;
}
static void dump_sample(void) {
    const struct TraceSample *s=&trace[(trace_next+TRACE_COUNT-trace_pending)%TRACE_COUNT];
    char msg[352];
    snprintf(msg,sizeof msg,"TRACE ms=%lu %s leg=%s front/right=%d/%d back_mm=%d fwd/side=%d/%d rpm_ID1234=%d/%d/%d/%d yaw_err_cdeg=%d ch0=%c ch7=%c yaw_src=%c byte_ms=%u yaw_ms=%u rate_ms=%u gap_ms=%u parse/tick/i2c/can_ms=%u/%u/%u/%u ore/line/drop/sum=%lu/%lu/%lu/%lu pin_ms=%u poll_rx=%lu rx_en=%X\r\n",
             (unsigned long)s->ms,s->why,legs[s->leg],s->front,s->right,s->back,s->forward,s->side,
             s->rpm[0],s->rpm[1],s->rpm[2],s->rpm[3],s->yaw_error,s->front_quality,s->right_quality,
             s->yaw_source,(unsigned)s->byte_age,(unsigned)s->yaw_age,(unsigned)s->rate_age,(unsigned)s->frame_gap,
             (unsigned)s->parse_lag,(unsigned)s->tick_gap,(unsigned)s->i2c_ms,(unsigned)s->can_ms,
             (unsigned long)s->overruns,(unsigned long)s->line_errors,
             (unsigned long)s->queue_drops,(unsigned long)s->checksum_errors,
             (unsigned)s->pin_age,(unsigned long)s->polled_bytes,(unsigned)s->rx_enable);
    platform_uart_write(msg);
    --trace_pending;
}
void app_init(void) {
    NavConfig chassis=nav_default_config();
    BaseConfig can=base_default_config();
    can.wire_per_rpm=1; /* Four chassis drives have S_Vel_IS disabled. */
    can.wire_limit=MAX_WHEEL_FIELD;
    can.emm_accel=100;
    can.skip_unchanged_velocity=true;
    chassis.max_rpm=MAX_WHEEL_FIELD; /* RPM, all four S_Vel_IS disabled */
    base_init(&bus,&can,&chassis);
    wit_imu_init(&imu);
    platform_watch_gyro_rx();
    heading_source='-';
    yaw_ref_set=false;
    rows_laser_init();
    state=READY;
    trace_next=trace_used=trace_pending=0;
    begin_leg(FORWARD,0,0);
    key_armed=false;
    key_sample=key_stable=0xff;
    back_mm=yaw_ref=0;
    used=0;
    reason="";
    report_ms=control_ms=0;
    platform_uart_write("WALL READY fw=" WALL_FW " | gyro heading | front -> right -> back 100 mm | K0 start; K1 stop\r\n");
}
void app_imu_byte(uint8_t byte, uint32_t now) {
    uint32_t previous=imu.sample.yaw_ms;
    bool valid=imu.sample.yaw_valid;
    if (wit_imu_feed(&imu,byte,now)==WIT_IMU_YAW_UPDATED && valid &&
        now-previous>peak_frame_gap_ms) peak_frame_gap_ms=now-previous;
}
void app_can_rx(const mc_frame_t *f, uint32_t now) { base_rx(&bus,f,true,false,now); }
static void press(uint32_t now) {
    if (state==TRACK || state==CHECK || state==STOPPING) return;
    if (bus.mode==BASE_FAULT && bus.stop_confirmed) {
        BaseConfig c=bus.c;
        NavConfig n=bus.nav;
        base_init(&bus,&c,&n);
    }
    if (!base_start(&bus,0)) return;
    trace_next=trace_used=trace_pending=0;
    trace_ms=now;
    bus.od.x_mm=bus.od.y_mm=0;
    begin_leg(FORWARD,now,0);
    back_mm=yaw_trim=0;
    success=false;
    yaw_ref_set=wit_imu_yaw_fresh(&imu,now,YAW_MAX_MS);
    yaw_ref=yaw_ref_set ? imu.sample.yaw_deg : 0;
    heading_deg=0;
    heading_source=yaw_ref_set ? 'G' : '-';
    peak_frame_gap_ms=0;
    GyroRxStats before_start;
    platform_read_gyro_stats(&before_start,true);
    (void)rows_laser_take_peak_ms();
    state=CHECK;
    reason="K0";
    report(now);
}
static void keys(uint32_t now, bool k0, bool k1) {
    uint8_t sample=k1 ? 2u : (k0 ? 1u : 0u);
    if (sample!=key_sample) {
        key_sample=sample;
        key_ms=now;
        return;
    }
    if (sample==key_stable || now-key_ms<25u) return;
    key_stable=sample;
    if (!sample) key_armed=true;
    else if (sample&2u) {
        key_armed=false;
        stop_run("K1",false);
    } else if (key_armed) {
        key_armed=false;
        press(now);
    }
}
void app_console_byte(uint8_t byte,uint32_t now) {
    if (byte!='\r' && byte!='\n') {
        if (used<sizeof line) line[used++]=(char)byte;
        return;
    }
    if (used && used<sizeof line) {
        line[used]=0;
        if (!strcmp(line,"status")) report(now);
        if (!strcmp(line,"imu")) {
            GyroRxStats rx;
            char msg[180];
            platform_read_gyro_stats(&rx,false);
            snprintf(msg,sizeof msg,"IMU pin_ms=%u byte_ms=%u yaw_ms=%u edges=%lu bytes=%lu yaw_frames=%lu poll_rx=%lu rx_en=%X\r\n",
                     (unsigned)irq_age_ms(now,rx.last_edge_ms,rx.edges!=0),
                     (unsigned)irq_age_ms(now,rx.last_ms,rx.bytes!=0),
                     (unsigned)irq_age_ms(now,imu.sample.yaw_ms,imu.sample.yaw_valid),
                     (unsigned long)rx.edges,(unsigned long)rx.bytes,(unsigned long)imu.sample.yaw_seq,
                     (unsigned long)rx.polled_bytes,(unsigned)rx.rx_enable);
            platform_uart_write(msg);
        }
        if (!strcmp(line,"laser")) {
            NavRange ranges[NAV_SENSOR_COUNT];
            int mm[NAV_SENSOR_COUNT];
            char msg[112];
            rows_laser_snapshot(ranges);
            for (unsigned i=0; i<NAV_SENSOR_COUNT; ++i)
                mm[i]=fresh_hit(&ranges[i],now) ? (int)ranges[i].mm : -1;
            uint8_t lines=rows_laser_bus_lines();
            snprintf(msg,sizeof msg,"LASER SDA=%u SCL=%u front=%d left=%d right=%d rear=%d mm weak_mask=0x%02X\r\n",
                     (unsigned)(lines&1u),(unsigned)(lines>>1),mm[NAV_FRONT],mm[NAV_LEFT],
                     mm[NAV_RIGHT],mm[NAV_REAR],(unsigned)rows_laser_weak_mask());
            platform_uart_write(msg);
        }
        if (!strcmp(line,"trace")) {
            if (state==DONE || state==STOPPED) trace_pending=trace_used;
            else platform_uart_write("TRACE available after a completed or stopped run\r\n");
        }
        if (!strcmp(line,"stop")) stop_run("UART",false);
    }
    used=0;
}

static void drive(float turn,float ca,float sa,uint32_t now) {
    float wheels[4];
    float f=forward_command(), l=left_command();
    nav_mix(&bus.nav,f*ca+l*sa,l*ca-f*sa,turn,wheels);
    base_command_raw(&bus,wheels,now);
}
static float braking_speed(float remaining, float cruise) {
    if (remaining<=0) return 0;
    /* Invert d = v*response + v*v/(2*braking), including the final approach. */
    float delay_speed=planned_braking*response_s;
    float limit=sqrtf(delay_speed*delay_speed+2.f*planned_braking*remaining)-delay_speed;
    return clamp(limit,3.95f,cruise);
}
/* Only the IMU sets the heading and yaw rate. Align the timestamp of
   the 10 Hz yaw sample to this tick with the IMU's own rate if available. */
static bool update_heading(uint32_t now,float *rate) {
    heading_source='-';
    if (!wit_imu_yaw_fresh(&imu,now,YAW_MAX_MS)) return false;
    if (!yaw_ref_set) {
        yaw_ref=imu.sample.yaw_deg;
        yaw_ref_set=true;
    }
    *rate=wit_imu_gyro_fresh(&imu,now,150) ? imu.sample.gyro_z_dps : 0.f;
    uint32_t age=now-imu.sample.yaw_ms;
    heading_deg=wit_imu_wrap_deg(imu.sample.yaw_deg-yaw_ref+*rate*(age*.001f));
    heading_source='G';
    return true;
}

static bool wheels_stopped_after(const NavInput *in,uint32_t since) {
    if (!in->odom_ok || in->peak_wheel_mm_s>2.f) return false;
    for (unsigned i=0; i<NAV_WHEEL_COUNT; ++i)
        if ((int32_t)(bus.speed_ms[i]-since)<=0) return false;
    return true;
}

static void control(uint32_t now,float dt) {
    NavInput in={0};
    in.now_ms=now;
    if (bus.fault) { stop_run("CAN",false); return; }
    float rate=0;
    in.yaw_ok=update_heading(now,&rate);
    if (!in.yaw_ok) {
        zero_motion(now);
        reason="WAIT GYRO";
        return;
    }
    float yaw=heading_deg;
    base_nav_feedback(&bus,&in,yaw);
    if (bus.mode!=BASE_CYCLE || (leg==BACK && !in.odom_ok)) {
        zero_motion(now);
        reason=bus.mode==BASE_CYCLE ? "WAIT ENCODERS" : "CAN ENABLE";
        return;
    }
    if (state==CHECK) state=TRACK;
    if (cmd_speed>50.f && fabsf(yaw)<6.f)
        yaw_trim=clamp(yaw_trim-1.8f*yaw*dt,-5.f,5.f);
    float turn=clamp(-4.f*yaw-.36f*rate+yaw_trim,-16,16);
    if (fabsf(yaw)<.12f && fabsf(rate)<.35f && fabsf(yaw_trim)<.3f) turn=0;
    if (fabsf(yaw)>15.f) {
        cmd_speed=acceleration=0;
        drive(turn,1.f,0.f,now);
        reason="ALIGN HEADING";
        return;
    }
    float ang=yaw*.01745329252f, ca=cosf(ang), sa=sinf(ang);
    float speed;
    if (leg==BACK) {
        back_mm=leg_origin-in.x_mm;
        float remaining=BACK_DISTANCE_MM-back_mm;
        if (remaining<=1.f) {
            zero_motion(now);
            reason="BACK SETTLING";
            if (in.peak_wheel_mm_s<=2.f) stop_run("BACK COMPLETE",true);
            return;
        }
        speed=braking_speed(remaining,BACK_MM_S);
        reason="BACK ENCODER";
    } else {
        update_wall_state(now);
        if (approach==BRAKE) {
            speed=0;
            reason="LEG BRAKE";
            if (cmd_speed<=1.9f) {
                zero_motion(now);
                if (wheels_stopped_after(&in,brake_ms)) {
                    reason=leg==FORWARD ? "FRONT WALL" : "RIGHT WALL";
                    record_sample(now);
                    if (leg==FORWARD) {
                        platform_uart_write("EVENT FRONT_WALL -> RIGHT\r\n");
                        begin_leg(RIGHT,now,-in.y_mm);
                    } else {
                        platform_uart_write("EVENT RIGHT_WALL -> BACK\r\n");
                        begin_leg(BACK,now,in.x_mm);
                    }
                    reason="START LEG";
                }
                return;
            }
        } else if (approach==APPROACH) {
            speed=APPROACH_MM_S;
            reason="APPROACH";
        } else {
            speed=leg==FORWARD ? FORWARD_MM_S : RIGHT_MM_S;
            reason="CRUISE";
        }
    }
    cmd_speed=smooth_speed(cmd_speed,speed,&acceleration,forward_accel,dt);
    drive(turn,ca,sa,now);
}

void app_tick(uint32_t now,bool k0,bool k1) {
    keys(now,k0,k1);
    rows_laser_poll(now);
    if ((state==CHECK||state==TRACK) && now-control_ms>=PERIOD_MS) {
        float dt=clamp((now-control_ms)*.001f,0,.05f);
        control_ms=now;
        control(now,dt);
    }
    base_poll(&bus,now,platform_can_send,NULL);
    if ((state==CHECK || state==TRACK) && now-trace_ms>=250) {
        record_sample(now);
        trace_ms=now;
    }
    if (state==STOPPING && bus.stop_confirmed) {
        state=success && !bus.fault ? DONE : STOPPED;
        if (bus.fault) reason="CAN";
        record_sample(now);
        report(now);
    }
    if (trace_pending && now-trace_tx_ms>=40) {
        dump_sample();
        trace_tx_ms=now;
    }
    if ((state==CHECK || state==TRACK || state==STOPPING) && now-report_ms>=500) {
        report_ms=now;
        report(now);
    }
    platform_ready_led((state==READY||state==DONE||state==STOPPED) &&
                       wit_imu_yaw_fresh(&imu,now,YAW_MAX_MS));
}
