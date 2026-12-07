#include "app.h"
#include "arc_entry.h"
#include "base_bus.h"
#include "platform.h"
#include "rows_laser.h"
#include "wit_imu.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { ENTRY_RAYS=(1u<<NAV_FRONT)|(1u<<NAV_LEFT), ALL_RAYS=15u };
typedef enum { READY,RUN,STOPPING,DONE,STOPPED } State;
static const char *const names[]={"READY","RUN","STOPPING","DONE","STOPPED"};
static State state;
static BaseBus bus;
static ArcRoute arc;
static wit_imu_t imu;
static uint32_t started,control_ms,report_ms,settle_ms,key_ms;
static bool have_yaw,success,release_seen,settling;
static unsigned raw_key,stable_key;
static float heading,yaw_error,trim,travel;
static const char *reason="K0";
static char line[16];
static unsigned used;

static float clamp(float x,float lo,float hi) { return fmaxf(lo,fminf(x,hi)); }
static int range_mm(const NavRange *r,uint32_t now) {
    return r->kind==NAV_HIT && r->mm>0 && now-r->stamp_ms<=200 ? (int)r->mm : -1;
}
static void report(uint32_t now) {
    NavRange r[4]; char s[240];
    rows_laser_snapshot(r);
    snprintf(s,sizeof s,"ARC110 %s %s phase=%u mm=%d cmdF/R=%d/%d encF/R=%d/%d peakF/R=%d/%d exitF/vR=%d/%d F/B/L/R=%d/%d/%d/%d yaw_cdeg=%d center=%d t=%lu rev=ARC1\r\n",
        names[state],reason,arc.phase,(int)travel,(int)arc.forward,(int)arc.right,
        (int)arc.measured_f,(int)arc.measured_r,(int)arc.peak_f,(int)arc.peak_r,arc.exit_front,arc.exit_right_speed,
        range_mm(&r[0],now),range_mm(&r[1],now),range_mm(&r[2],now),range_mm(&r[3],now),
        (int)(yaw_error*100),(int)arc.row.gap_mm,(unsigned long)(state==READY ? 0 : now-started));
    platform_uart_write(s);
}
static void start(uint32_t now) {
    if (state==RUN || state==STOPPING || raw_key==2 || stable_key==2) return;
    if (bus.mode==BASE_FAULT && bus.stop_confirmed) {
        BaseConfig c=bus.c; NavConfig n=bus.nav; base_init(&bus,&c,&n);
    }
    if (!base_start(&bus,0)) return;
    arc=(ArcRoute){0}; arc_entry_begin(&arc.entry); arc.exit_front=-1;
    bus.od.x_mm=bus.od.y_mm=0;
    have_yaw=wit_imu_yaw_fresh(&imu,now,300);
    if (have_yaw) heading=imu.sample.yaw_deg;
    started=report_ms=control_ms=now;
    yaw_error=trim=travel=0; settling=success=false;
    rows_laser_set_mask(ENTRY_RAYS);
    state=RUN; reason="ENTRY"; report(now);
}
static void stop(const char *why,bool ok) {
    if (state!=RUN) return;
    arc.forward=arc.right=0; success=ok; reason=why; state=STOPPING;
    base_stop(&bus);
}
static void hold(uint32_t now) {
    const float zero[4]={0};
    arc.forward=arc.right=0; arc.entry.accel=arc.entry.fwd=arc.entry.right=0;
    arc.corner.command_forward=arc.corner.command_right=arc.corner.accel_f=arc.corner.accel_r=0;
    arc.row.speed=arc.row.right_accel=arc.row.forward_trim=arc.row.trim_accel=0;
    base_command_raw(&bus,zero,now);
}
static void control(uint32_t now,float dt) {
    if (bus.fault) { stop("CAN",false); return; }
    if (now-started>55000u) { stop("ROUTE TIMEOUT",false); return; }
    NavInput in={0}; in.now_ms=now;
    in.yaw_ok=wit_imu_yaw_fresh(&imu,now,300);
    if (!in.yaw_ok) { reason="WAIT GYRO"; settling=false; hold(now); return; }
    if (!have_yaw) { heading=imu.sample.yaw_deg; have_yaw=true; }
    float rate=wit_imu_gyro_fresh(&imu,now,150) ? imu.sample.gyro_z_dps : 0;
    float yaw=wit_imu_wrap_deg(imu.sample.yaw_deg-heading+rate*((now-imu.sample.yaw_ms)*.001f));
    yaw_error=-yaw;
    base_nav_feedback(&bus,&in,yaw);
    if (!in.odom_ok) { reason="WAIT WHEELS"; settling=false; hold(now); return; }
    float ca=cosf(yaw*.01745329252f),sa=sinf(yaw*.01745329252f);
    float vf=ca*in.vx_mm_s-sa*in.vy_mm_s,vr=-sa*in.vx_mm_s-ca*in.vy_mm_s;
    travel=arc.phase<2 ? in.x_mm : -in.y_mm;
    if (!arc.all_rays && in.x_mm+vf*in.odom_age_ms*.001f>2700.f) {
        rows_laser_set_mask(ALL_RAYS); arc.all_rays=true;
    }
    NavRange rays[4]; rows_laser_snapshot(rays);
    int result=arc_route_tick(&arc,&in,rays,vf,vr,yaw,dt);
    reason=arc.reason;
    if (result<0) { stop(reason,false); return; }
    if (result>0) {
        hold(now);
        if (in.peak_wheel_mm_s>5.f || fabsf(rate)>2.f) { settling=false; return; }
        if (!settling) { settle_ms=now; settling=true; return; }
        if (now-settle_ms<100u) return;
        for (unsigned i=0;i<4;i++) if ((int32_t)(bus.speed_ms[i]-settle_ms)<=0) return;
        stop("RIGHT65",true); return;
    }
    settling=false;
    if (hypotf(arc.forward,arc.right)>40.f && fabsf(yaw)<6.f) trim=clamp(trim-1.8f*yaw*dt,-5,5);
    float turn=clamp(-4.f*yaw-.36f*rate+trim,-16,16),rpm[4];
    nav_mix(&bus.nav,ca*arc.forward-sa*arc.right,-ca*arc.right-sa*arc.forward,turn,rpm);
    base_command_raw(&bus,rpm,now);
}
void app_init(void) {
    BaseConfig c=base_default_config(); NavConfig n=nav_default_config();
    c.wire_per_rpm=1; c.wire_limit=700; c.emm_accel=100; c.skip_unchanged_velocity=true;
    n.max_rpm=c.wire_limit; base_init(&bus,&c,&n);
    wit_imu_init(&imu); platform_watch_gyro_rx(); rows_laser_init(); rows_laser_set_mask(ENTRY_RAYS);
    raw_key=stable_key=255; arc.exit_front=-1;
    platform_uart_write("ARC110 READY K0/arctest, K1/stop; tofcheck stationary; rev=ARC1\r\n");
}
void app_imu_byte(uint8_t b,uint32_t t) { wit_imu_feed(&imu,b,t); }
void app_can_rx(const mc_frame_t *f,uint32_t t) { base_rx(&bus,f,true,false,t); }
void app_console_byte(uint8_t b,uint32_t now) {
    if (b!='\r' && b!='\n') { if (used<sizeof line) line[used++]=(char)b; return; }
    if (used && used<sizeof line) {
        line[used]=0;
        if (!strcmp(line,"status")) report(now);
        else if (!strcmp(line,"arctest")) start(now);
        else if (!strcmp(line,"stop")) stop("UART",false);
        else if (!strcmp(line,"tofcheck") && state!=RUN && state!=STOPPING) rows_laser_set_mask(ALL_RAYS);
        else if (!strcmp(line,"tofdiag")) {
            NavRange r[4]; rows_laser_snapshot(r); char s[160];
            snprintf(s,sizeof s,"TOF F/B/L/R=%d/%d/%d/%d age_ms=%lu/%lu/%lu/%lu idle=%X weak=%X SDA/SCL=%X\r\n",
                range_mm(&r[0],now),range_mm(&r[1],now),range_mm(&r[2],now),range_mm(&r[3],now),
                (unsigned long)(now-r[0].stamp_ms),(unsigned long)(now-r[1].stamp_ms),
                (unsigned long)(now-r[2].stamp_ms),(unsigned long)(now-r[3].stamp_ms),
                (unsigned)rows_laser_stopped_mask(),(unsigned)rows_laser_weak_mask(),(unsigned)rows_laser_bus_lines());
            platform_uart_write(s);
        }
    }
    used=0;
}
void app_tick(uint32_t now,bool k0,bool k1) {
    unsigned k=k1?2u:k0?1u:0u;
    if (k!=raw_key) { raw_key=k; key_ms=now; }
    if (k!=stable_key && now-key_ms>=25) {
        stable_key=k;
        if (!k) release_seen=true;
        else if (k==2) { release_seen=false; stop("K1",false); }
        else if (release_seen) { release_seen=false; start(now); }
    }
    rows_laser_poll(now);
    if (state==RUN && now-control_ms>=10u) {
        float dt=fminf(.05f,(now-control_ms)*.001f); control_ms=now; control(now,dt);
    }
    base_poll(&bus,now,platform_can_send,NULL);
    if (state==STOPPING && bus.stop_confirmed) {
        arc.measured_f=arc.measured_r=0; state=success && !bus.fault ? DONE : STOPPED;
        if (bus.fault) reason="CAN";
        report(now);
    }
    if (state==RUN && now-report_ms>=250u) { report_ms=now; report(now); }
    platform_ready_led(state!=RUN && state!=STOPPING && wit_imu_yaw_fresh(&imu,now,300));
}
