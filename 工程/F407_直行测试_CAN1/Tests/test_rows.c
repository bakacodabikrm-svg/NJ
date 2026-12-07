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

static const double pi = 3.141592653589793;
static double x, y, heading, yaw_rate, wheel_rpm[5], turns[5];
static int active[5], staged[5], batch_mask;
static uint32_t now;
static bool reply_pending, done, stopped, moving, has_moved, lasers_off;
static bool forward_layout, add_slip;
static bool at_centre[7], at_end[7];
static int blind_sensor;
static unsigned visited;
static mc_frame_t reply;
static NavRange samples[4];
static uint8_t weak_mask;
static char report[200];
static double beam(unsigned sensor);

void platform_uart_write(const char *s) {
    snprintf(report, sizeof report, "%s", s);
    if (strstr(s, "ROWS DONE")) done = true;
    if (strstr(s, "ROWS STOPPED")) stopped = true;
    if (done || strstr(s, "phase=CHANGE")) {
        const char *field = strstr(s, "lane=");
        /* The first CHANGE report captures the centre of the headland at the
           row end, before moving toward the next row. */
        int lane = field ? atoi(field+5)-1 : -1;
        if (lane >= 0 && lane < 7 && !at_end[lane]) {
            bool right = !(lane%2);
            int face = forward_layout ? (right ? NAV_FRONT : NAV_REAR) :
                                        (right ? NAV_RIGHT : NAV_LEFT);
            double centre_to_sensor = forward_layout ? 115 : 120;
            assert(fabs(heading)<1.3);
            assert(fabs(beam(face)-(200-centre_to_sensor))<35);
            assert(fabs(x - (right ? 2800 : 200)) < 35);
            at_end[lane]=true;
        }
    }
}
void platform_ready_led(bool on) { (void)on; }

bool platform_can_send(void *ctx, const mc_frame_t *f) {
    unsigned id = f->id >> 8, op = f->data[0];
    (void)ctx;
    assert(!reply_pending && !(f->id & 255) && f->data[f->dlc - 1] == 0x6b);
    if (op == 0xff) {
        assert(!id && batch_mask == 30);
        memcpy(active, staged, sizeof active);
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
        batch_mask |= 1 << id;
        break;
    case 0xfe: active[id] = staged[id] = 0; batch_mask = 0; break;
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

/* x=right, y=up on the published field plan. The gate has no physical walls
   outside the field. Each ridge is a solid rectangle, including its ends. */
static double beam_hit(double px, double py, double dx, double dy, bool vertical,
                       double coordinate, double lo, double hi) {
    double along = vertical ? dx : dy;
    if (fabs(along) < 1e-8) return 1e6;
    double t = (coordinate - (vertical ? px : py)) / along;
    double cross = (vertical ? py : px) + t * (vertical ? dy : dx);
    return t > 0 && cross >= lo && cross <= hi ? t : 1e6;
}
static double nearest(double a, double b) { return a < b ? a : b; }
static double beam(unsigned sensor) {
    static const double front[4] = {1,-1,0,0}, left[4] = {0,0,1,-1};
    double angle = heading * pi / 180., ca = cos(angle), sa = sin(angle);
    double dx = forward_layout ? ca * front[sensor] - sa * left[sensor] :
                                -sa * front[sensor] - ca * left[sensor];
    double dy = forward_layout ? -sa * front[sensor] - ca * left[sensor] :
                                 ca * front[sensor] - sa * left[sensor];
    double offset = sensor < 2 ? 115 : 120;
    double px = x + dx * offset, py = y + dy * offset;
    double d = beam_hit(px,py,dx,dy,true,0,0,4600);
    d = nearest(d,beam_hit(px,py,dx,dy,true,3000,0,4600));
    d = nearest(d,beam_hit(px,py,dx,dy,false,0,400,3000));
    d = nearest(d,beam_hit(px,py,dx,dy,false,4600,0,3000));
    for (unsigned i = 0; i < 6; ++i) {
        double a = i == 3 ? 600 : 400, b = 3000 - a, low = 400+700*i, high = low+300;
        d = nearest(d,beam_hit(px,py,dx,dy,true,a,low,high));
        d = nearest(d,beam_hit(px,py,dx,dy,true,b,low,high));
        d = nearest(d,beam_hit(px,py,dx,dy,false,low,a,b));
        d = nearest(d,beam_hit(px,py,dx,dy,false,high,a,b));
    }
    return d;
}
void rows_laser_snapshot(NavRange out[4]) { memcpy(out, samples, sizeof samples); }
uint8_t rows_laser_weak_mask(void) { return weak_mask; }
void rows_laser_init(void) { }
void rows_laser_poll(uint32_t ms) { (void)ms; }

static void check_clearance(void) {
    double ca = fabs(cos(heading * pi / 180.)), sa = fabs(sin(heading * pi / 180.));
    double hx = 140*ca + 125*sa, hy = 125*ca + 140*sa;
    if (forward_layout) { double tmp=hx; hx=hy; hy=tmp; }
    assert(x-hx > 0 && x+hx < 3000 && y+hy < 4600 && y-hy > -1000);
    if (y-hy < 0) assert(x+hx < 400);
    for (unsigned i = 0; i < 6; ++i) {
        double a = i == 3 ? 600 : 400, low = 400 + 700*i;
        assert(x+hx < a || x-hx > 3000-a || y+hy < low || y-hy > low+300);
    }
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
static void tick(bool k0, bool k1) {
    double w[5];
    moving = false;
    for (int i = 1; i <= 4; ++i) {
        wheel_rpm[i] += (active[i] - wheel_rpm[i])/45.;
        turns[i] += wheel_rpm[i]/60000.;
        w[i] = wheel_rpm[i]*pi*75./60. * (i < 3 ? 1 : -1);
        if (fabs(w[i]) > 3) moving = has_moved = true;
    }
    double f = (w[1]+w[2]+w[3]+w[4])*.25;
    double l = (-w[1]+w[3]+w[2]-w[4])*.25;
    yaw_rate = (-w[1]+w[3]-w[2]+w[4])*.25 / 190. * 180./pi;
    double yaw = heading*pi/180.;
    if (add_slip) l *= .93;
    double longitudinal = cos(yaw)*f-sin(yaw)*l;
    double transverse = -sin(yaw)*f-cos(yaw)*l;
    x += (forward_layout ? longitudinal : transverse)*.001;
    y += (forward_layout ? transverse : longitudinal)*.001;
    heading += yaw_rate*.001;
    if (add_slip && now == 9500) heading+=.75;
    if (!(now%10)) {
        check_clearance();
        for (unsigned i=0; i<7; ++i) {
            if (fabs(x-1500)<15 && fabs(y-200-700*i)<100 && !at_centre[i]) {
                assert(i==visited);
                at_centre[i] = true;
                visited++;
            }
        }
    }
    if (!(now%100)) {
        imu_frame(0x53,heading-52.,180.);
        imu_frame(0x52,yaw_rate,2000.);
    }
    for (unsigned s=0; s<4; ++s) {
        if (now%52 != 13*s) continue;
        double d = beam(s);
        samples[s].stamp_ms = now;
        bool offline = lasers_off || blind_sensor == (int)s;
        bool weak = d > 2500 && !offline;
        weak_mask &= (uint8_t)~(1U << s);
        if (weak) weak_mask |= (uint8_t)(1U << s);
        samples[s].mm = d > 2500 || offline ? 0 : (float)d;
        samples[s].kind = weak || offline ? NAV_UNKNOWN : NAV_HIT;
    }
    if (reply_pending) { reply_pending = false; app_can_rx(&reply,now); }
    app_tick(now++,k0,k1);
}
static void advance(unsigned ms, bool k0, bool k1) { while(ms--) tick(k0,k1); }
static void reset(void) {
    now = batch_mask = visited = weak_mask = 0;
    blind_sensor=-1;
    x=200; y=-500; heading=yaw_rate=0;
    reply_pending=done=stopped=moving=has_moved=lasers_off=forward_layout=add_slip=false;
    memset(active,0,sizeof active); memset(staged,0,sizeof staged);
    memset(wheel_rpm,0,sizeof wheel_rpm); memset(turns,0,sizeof turns);
    memset(samples,0,sizeof samples); memset(at_centre,0,sizeof at_centre);
    memset(at_end,0,sizeof at_end);
    *report=0; app_init();
}
static void issue(const char *s) {
    while (*s) app_console_byte((uint8_t)*s++, now);
    app_console_byte('\r',now);
}
static void start(void) { advance(250,false,false); advance(60,true,false); }
static void run_route(unsigned lanes, const char *cmd, bool mirrored, bool entry, bool slip) {
    reset(); forward_layout=mirrored; add_slip=slip;
    if (mirrored) issue("layout forward");
    if (entry) { issue("start entry"); y=200; }
    if(cmd)issue(cmd);
    start();
    while (!done && !stopped && now < 420000) tick(false,false);
    if (!done) {
        issue("status");
        printf("FAIL expected %u lanes: t=%u xy=(%.1f,%.1f) yaw=%.2f report=%s\n",
               lanes,(unsigned)now,x,y,heading,report); fflush(stdout);
    }
    assert(done && visited == lanes);
    for (unsigned i=0; i<lanes; ++i) assert(at_end[i]);
    advance(500,false,false); assert(!moving);
    assert(fabs(x - ((lanes % 2) ? 2800 : 200)) < 35 && fabs(y-200-700*(lanes-1)) < 35);
    printf("PASS %u lanes, t=%.2f s rest=(%.1f, %.1f) mm\n",lanes,now*.001,x,y);
}
int main(void) {
    run_route(3,NULL,false,false,false);
    run_route(7,"lanes 7",false,false,false);
    run_route(2,"lanes 2",true,true,false);
    run_route(3,NULL,false,false,true);
    reset(); advance(300,true,false); assert(!has_moved);
    start(); advance(3000,false,false); assert(has_moved);
    advance(900,false,true); assert(stopped && !moving);
    reset(); lasers_off=true; start(); advance(2500,false,false); assert(!has_moved);
    reset(); start(); advance(1800,false,false); assert(moving);
    lasers_off=true; advance(1500,false,false); assert(!moving && !done);
    reset(); start();
    while(x<700 && now<30000)tick(false,false);
    assert(x>=700 && moving);
    double before=x;
    blind_sensor=NAV_RIGHT;
    advance(1500,false,false);
    assert(!moving && !done && x-before<80);
    puts("PASS K0 edge, K1 stop, disconnected ranges before start and range loss in motion");
    return 0;
}
