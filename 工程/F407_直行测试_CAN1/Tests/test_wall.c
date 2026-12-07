/* Hardware-independent end-to-end test: the firmware sees only bytes and
   range samples. Ground truth comes from a separate four-wheel vehicle. */
#include "app.h"
#include "nav.h"
#include "platform.h"
#include "rows_laser.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double pi=3.141592653589793;
enum { MAX_WHEEL_FIELD=700 };
static uint32_t now;
static int active[5], staged[5], batch_mask;
static double wheel_rpm[5], turns[5], pose_x, pose_y, yaw, yaw_rate, forward_speed;
static double cruise_peak, approach_peak, closest, max_yaw, forward_at_stop;
static bool reply_pending, done, stopped, moved, weak_seen, outlier_seen;
static unsigned front_hits_after_search;
static unsigned stop_mask, bad_samples;
static bool side_noise, observe_sync, imu_disconnected, range_jitter, replay_scatter;
static unsigned side_glitches, missing_mask, zero_batches;
static unsigned laser_period;
static double laser_max_range;
static bool matched_drives;
static unsigned front_events, right_events;
static double at_front_y, at_right_y, at_right_x;
static double lateral_grip, right_wall_x, turn_disturbance_dps;
static unsigned lost_mask;
static int stale, near_phase;
static double rear_wall_y;
static NavRange range[4];
static uint8_t weak;
static mc_frame_t reply;
static char message[220];
static double optical_sample[4];

void platform_uart_write(const char *s) {
    snprintf(message,sizeof message,"%s",s);
    if (strstr(s,"WALL DONE")) { done=true; forward_at_stop=forward_speed; }
    if (strstr(s,"WALL STOPPED")) stopped=true;
    if (strstr(s,"EVENT FRONT_WALL -> RIGHT")) {
        assert(!front_events && !right_events);
        ++front_events;
        at_front_y=pose_y;
    }
    if (strstr(s,"EVENT RIGHT_WALL -> BACK")) {
        assert(front_events==1 && !right_events);
        ++right_events;
        at_right_y=pose_y;
        at_right_x=pose_x;
    }
}
void platform_ready_led(bool on) { (void)on; }
void platform_read_gyro_stats(GyroRxStats *out, bool reset_peaks) { (void)reset_peaks; *out=(GyroRxStats){0}; }
void platform_watch_gyro_rx(void) {}
uint32_t rows_laser_take_peak_ms(void) { return 0; }
bool platform_can_send(void *ctx, const mc_frame_t *f) {
    unsigned id = f->id >> 8, op = f->data[0];
    (void)ctx;
    assert(!reply_pending && !(f->id & 255) && f->data[f->dlc - 1] == 0x6b);
    if (op == 0xff) {
        assert(!id && batch_mask == 30);
        memcpy(active, staged, sizeof active);
        if (observe_sync && !active[1] && !active[2] && !active[3] && !active[4]) ++zero_batches;
        batch_mask = 0;
        return true;
    }
    assert(id >= 1 && id <= 4);
    memset(&reply, 0, sizeof reply);
    reply.id = f->id;
    reply.dlc = 3;
    reply.data[0] = (uint8_t)op;
    reply.data[1] = 2;
    switch (op) {
    case 0xf3: break;
    case 0xf6:
        assert(f->dlc == 7 && f->data[5] == 1);
        staged[id] = ((f->data[2] << 8) | f->data[3]) * (f->data[1] ? -1 : 1);
        assert(abs(staged[id]) <= MAX_WHEEL_FIELD);
        batch_mask |= 1 << id;
        break;
    case 0xfe: stop_mask |= 1U<<id; active[id] = staged[id] = 0; batch_mask = 0; break;
    case 0x3a: reply.data[1] = 1; break;
    case 0x35: {
        unsigned rpm = (unsigned)(fabs(wheel_rpm[id]) + .5);
        reply.dlc = 5;
        reply.data[1] = wheel_rpm[id] < 0;
        reply.data[2] = (uint8_t)(rpm >> 8);
        reply.data[3] = (uint8_t)rpm;
        break;
    }
    case 0x36: {
        uint32_t count = (uint32_t)(fabs(turns[id]) * 65536);
        reply.dlc = 7;
        reply.data[1] = turns[id] < 0;
        for (unsigned j = 0; j < 4; ++j) reply.data[5-j] = (uint8_t)(count >> (8*j));
        break;
    }
    default: assert(0);
    }
    reply.data[reply.dlc-1] = 0x6b;
    reply_pending = true;
    return true;
}

static void imu_frame(uint8_t type, double value, double full_scale) {
    uint8_t data[11] = {0x55};
    unsigned n = (uint16_t)(int16_t)(value * 32768. / full_scale);
    data[1] = type;
    data[6] = (uint8_t)n;
    data[7] = (uint8_t)(n >> 8);
    for (int i = 0; i < 10; ++i) data[10] += data[i];
    for (int i = 0; i < 11; ++i) app_imu_byte(data[i],now);
}

void rows_laser_snapshot(NavRange out[4]) { memcpy(out,range,sizeof range); }
void rows_laser_init(void) {}
uint8_t rows_laser_bus_lines(void) { return 3u; }
void rows_laser_poll(uint32_t ms) { (void)ms; }
uint8_t rows_laser_weak_mask(void) { return weak; }

/* The true front wall is y=3200 and the true left wall x=0. Vehicle x
   increases to its right. 115/120 mm offsets are to the optical windows. */
static double front_mm(void) { return (3200.-pose_y)/cos(yaw*pi/180.)-115.; }
static double left_mm(void) { return pose_x/cos(yaw*pi/180.)-120.; }
static double rear_mm(void) { return (pose_y-rear_wall_y)/cos(yaw*pi/180.)-115.; }

static void range_sample(unsigned face) {
    if (stale==(int)face) return;
    double d=optical_sample[face];
    /* Raw optical acquisition precedes its completion timestamp. The delayed
       geometry follows the moving vehicle and is independent for each face. */
    if (!d)return;
    unsigned mask=1u<<face;
    bool disconnected=((lost_mask|missing_mask)&mask)!=0;
    missing_mask &= ~mask;
    if (face==NAV_LEFT && side_noise && now>=1200 && (now/laser_period)%7==0) {
        d=(side_glitches++ % 2) ? 526. : 174.;
    }
    if (range_jitter) {
        static const int front_noise[9]={-4,1,3,-1,2,4,-2,-3,0};
        static const int left_noise[7]={2,-4,3,1,-3,4,-2};
        unsigned frame=now/laser_period;
        if (face==NAV_FRONT) d+=front_noise[frame%9];
        if (face==NAV_LEFT) d+=left_noise[frame%7];
    }
    if (replay_scatter) {
        /* Residuals around the stationary CH0/CH4 values read on COM18.
           Add them to simulated geometry; these are not moving-vehicle data. */
        static const int front[8]={0,0,0,1,-4,-3,1,1};
        static const int left[8]={32,10,-5,3,6,-24,-60,-29};
        unsigned frame=(now/laser_period)%8;
        if (face==NAV_FRONT) d+=front[frame];
        if (face==NAV_LEFT) d+=left[frame];
    }
    weak &= (uint8_t)~(1U<<face);
    if (face==NAV_FRONT && bad_samples && d<950 && d>450) {
        d=60; --bad_samples; outlier_seen=true;
    }
    if (d>laser_max_range && !disconnected) {
        weak |= (uint8_t)(1U<<face);
        if (face==NAV_FRONT) weak_seen=true;
    }
    range[face].kind=disconnected || d>laser_max_range ? NAV_UNKNOWN : NAV_HIT;
    if (face==NAV_FRONT && weak_seen && range[face].kind==NAV_HIT) ++front_hits_after_search;
    range[face].mm=range[face].kind==NAV_HIT ? (float)floor(d+.5) : 0;
    range[face].stamp_ms=now;
}

static void tick(bool k0, bool k1) {
    double w[5];
    for (unsigned i=1; i<=4; ++i) {
        /* Independently lag all real shafts behind their staged CAN goals. */
        wheel_rpm[i]+=(active[i]-wheel_rpm[i])/(i==2 && !matched_drives ? 78. : 52.);
        turns[i]+=wheel_rpm[i]/60000.;
        w[i]=wheel_rpm[i]*pi*75./60.*(i<3 ? 1 : -1);
    }
    double f=(w[1]+w[2]+w[3]+w[4])*.25;
    double l=(-w[1]+w[2]+w[3]-w[4])*.25;
    yaw_rate=(-w[1]-w[2]+w[3]+w[4])*.25/190.*180./pi;
    if (fabs(f)>100.) yaw_rate+=turn_disturbance_dps;
    /* Lateral tyre slip affects the physical pose, not the shaft encoders. */
    l*=lateral_grip;
    double a=yaw*pi/180.;
    forward_speed=cos(a)*f-sin(a)*l;
    pose_y+=forward_speed*.001; pose_x+=(-sin(a)*f-cos(a)*l)*.001;
    yaw+=yaw_rate*.001;
    double d=front_mm();
    if (fabs(f)>2 || fabs(l)>2) moved=true;
    if (d<closest) closest=d;
    if (fabs(yaw)>max_yaw) max_yaw=fabs(yaw);
    if (d<1600 && d>400 && forward_speed>cruise_peak) cruise_peak=forward_speed;
    if (d<95 && d>76) {
        near_phase=1;
        if (forward_speed>approach_peak) approach_peak=forward_speed;
    }
    assert(d>0 && left_mm()>0);
    if (!(now%100) && !imu_disconnected) {
        imu_frame(0x53,yaw-52.,180.);
        imu_frame(0x52,yaw_rate,2000.);
    }
    for (unsigned i=0; i<4; ++i) {
        unsigned ready=13*i;
        if (now%laser_period==ready) range_sample(i);
        if ((now+52)%laser_period==ready)
            optical_sample[i]=i==NAV_FRONT ? front_mm() : i==NAV_LEFT ? left_mm() :
                              i==NAV_REAR ? rear_mm() : (right_wall_x-pose_x)/cos(a)-120.;
    }
    if (reply_pending) { reply_pending=false; app_can_rx(&reply,now); }
    app_tick(now++,k0,k1);
}
static void advance(unsigned ms,bool k0,bool k1) { while(ms--) tick(k0,k1); }
static void issue_status(void) {
    const char *p="status\r"; while(*p)app_console_byte((uint8_t)*p++,now);
}
static void reset(double start_left,double start_front) {
    pose_x=start_left+120; pose_y=3200.-start_front-115.;
    rear_wall_y=pose_y-115.-3600.;
    right_wall_x=pose_x+120.+3600.;
    lateral_grip=.94;
    turn_disturbance_dps=0.;
    front_events=right_events=0;
    at_front_y=at_right_y=at_right_x=0;
    now=batch_mask=weak=stop_mask=bad_samples=near_phase=front_hits_after_search=0;
    side_noise=observe_sync=imu_disconnected=range_jitter=replay_scatter=false;
    side_glitches=lost_mask=missing_mask=zero_batches=0;
    laser_period=52;
    laser_max_range=2200.;
    matched_drives=false;
    closest=start_front; yaw=yaw_rate=max_yaw=0;
    forward_speed=cruise_peak=approach_peak=forward_at_stop=0;
    reply_pending=done=stopped=moved=weak_seen=outlier_seen=false; stale=-1;
    memset(wheel_rpm,0,sizeof wheel_rpm); memset(turns,0,sizeof turns);
    memset(active,0,sizeof active); memset(staged,0,sizeof staged);
    memset(range,0,sizeof range); memset(message,0,sizeof message);
    memset(optical_sample,0,sizeof optical_sample);
    app_init();
}
static void start(void) { advance(300,false,false); advance(80,true,false); }
static bool still(void) {
    for (unsigned i=1; i<=4; ++i) if (active[i] || fabs(wheel_rpm[i])>.5)return false;
    return true;
}
/* Check the phase switches against physical pose instead of the firmware's
   own odometry. Inputs arrive with independent sampling and transport delays. */
static void route(bool jitter) {
    reset(250,3950);
    right_wall_x=pose_x+120.+820.;
    laser_period=100; laser_max_range=4000.; matched_drives=true;
    range_jitter=jitter; bad_samples=jitter ? 1 : 0;
    lost_mask=(1u<<NAV_LEFT)|(1u<<NAV_REAR);
    double start_x=pose_x, peak_right=0;
    unsigned full_speed_ms=0;
    start();
    while (!done && !stopped && now<30000) {
        double old_x=pose_x;
        tick(false,false);
        if (!front_events) {
            if (active[1]==153 && active[2]==153 && active[3]==-153 && active[4]==-153) ++full_speed_ms;
            assert(fabs(pose_x-start_x)<3.);
        } else if (!right_events) {
            peak_right=fmax(peak_right,1000.*(pose_x-old_x));
            assert(fabs(pose_y-at_front_y)<3.);
        }
    }
    assert(front_events==1 && right_events==1 && done && !stopped && still() && stop_mask==30);
    assert(full_speed_ms>175 && peak_right>150. && closest>=68.);
    assert(fabs(3200.-at_front_y-115.-75.)<7.);
    assert(fabs(right_wall_x-at_right_x-120.-75.)<8.);
    assert(fabs((at_right_y-pose_y)-100.)<5.);
    assert(!jitter || outlier_seen);
    issue_status();
    assert(strstr(message,"DONE BACK COMPLETE") && strstr(message,"leg=BACK"));
}

static void independent_wall_events(void) {
    reset(250,3000);
    laser_max_range=4000.; laser_period=100;
    right_wall_x=pose_x+120.+65.; /* right window is near a wall during forward */
    lost_mask=1u<<NAV_FRONT;
    start(); advance(1100,false,false);
    assert(moved && forward_speed>400. && !front_events && !right_events);
    right_wall_x=pose_x+120.+1600.;
    lost_mask=1u<<NAV_RIGHT;
    while (!front_events && now<18000) tick(false,false);
    double x=pose_x;
    advance(800,false,false);
    assert(front_events==1 && !right_events && !done && pose_x-x>70.);
    lost_mask=1u<<NAV_FRONT;
    while (!done && now<32000) tick(false,false);
    assert(right_events==1 && done && still());
    assert(fabs(at_right_y-pose_y-100.)<5.);
}
static void stale_active_wall(bool right) {
    reset(200,3200);
    right_wall_x=pose_x+120.+2000.;
    laser_max_range=4000.; laser_period=100;
    start();
    while ((right ? !front_events || right_wall_x-pose_x-120.>1550. : front_mm()>2500.) && now<20000)
        tick(false,false);
    assert(!right_events && !done);
    stale=right ? NAV_RIGHT : NAV_FRONT;
    double x=pose_x, y=pose_y;
    advance(600,false,false);
    assert(!done && front_events==(right ? 1u : 0u) && !right_events);
    assert((right ? pose_x-x : pose_y-y)>150.);
    stale=-1;
    while (!done && now<35000) tick(false,false);
    assert(done && still() && right_events==1);
}
static void yaw_and_manual_stop(void) {
    reset(250,3900); laser_period=100; laser_max_range=4000.;
    imu_disconnected=true;
    start(); advance(450,false,false);
    assert(!moved);
    imu_disconnected=false;
    while (forward_speed<250. && now<3500) tick(false,false);
    assert(forward_speed>=250.);
    imu_disconnected=true;
    advance(3200,false,false);
    assert(still() && !front_events && !done);
    yaw=12.; imu_disconnected=false;
    while ((fabs(yaw)>1.5 || forward_speed<30.) && now<12000) tick(false,false);
    assert(fabs(yaw)<1.5 && forward_speed>=30.);
    advance(500,false,true);
    assert(still() && stopped && !done);
    double y=pose_y;
    advance(1000,false,false);
    assert(still() && fabs(pose_y-y)<1.);
}
int main(void) {
    route(false);
    route(true);
    independent_wall_events();
    stale_active_wall(false);
    stale_active_wall(true);
    yaw_and_manual_stop();
    puts("PASS forward wall, right wall, encoder retreat, gyro hold and K1");
    return 0;
}
