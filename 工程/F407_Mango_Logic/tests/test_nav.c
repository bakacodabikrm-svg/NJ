#include "../nav.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

#define CHECK(x)                                                                                       \
    do {                                                                                               \
        if (!(x)) {                                                                                    \
            printf("nav failure line %d: %s\n", __LINE__, #x);                                         \
            return 1;                                                                                  \
        }                                                                                              \
    } while (0)
#include "field_fixture.h"
static int mission(bool lose_edge) {
    NavConfig c = nav_default_config();
    Nav n;
    NavInput in = {0};
    NavOutput o;
    int j, visited = 0, picked = 0, stays = 0;
    int missing_since = -1;
    float x = 200, y = -500;
    in.yaw_ok = in.odom_ok = true;
    in.yaw_deg = -172;
    CHECK(nav_start(&n, &c, in.yaw_deg));
    for (j = 0; j < 20000; j++) {
        in.now_ms = (uint32_t)(j * 10);
        in.x_mm = x;
        in.y_mm = y;
        ranges(&c, &in, x, y);
        /* First ridge ends at y=700. At normal transfer speed the inward
           window recovers outside the original +/-60 mm recognition band. */
        if (lose_edge && missing_since < 0 && n.phase == NAV_SHIFT && n.lane == 0 && y >= 697)
            missing_since = j;
        if (missing_since >= 0 && j - missing_since < 54)
            in.range[NAV_REAR].kind = NAV_UNKNOWN;
        if (missing_since >= 0 && j - missing_since == 54) {
            CHECK(n.phase == NAV_SHIFT && y > 760 && !n.opening_seen);
        }
        if (n.phase == NAV_ROW) {
            visited |= 1 << n.lane;
            if (n.lane == 1 && !picked && !n.picking)
                CHECK(nav_pick_at(&n, &c, 1500));
        }
        nav_step(&n, &c, &in, false, stays == 0, &o);
        if (o.pick_ready && !stays && !picked) {
            CHECK(n.lane == 1 && n.dir == -1 && fabs(x - 1500) <= 5);
            stays = 12;
        }
        if (stays && --stays == 0) {
            nav_pick_done(&n);
            picked = 1;
        }
        x += o.vx_mm_s * .01f;
        y += o.vy_mm_s * .01f;
        wheel_feedback(&c, &o, &in);
        CHECK(geometry(&c, x, y) == 0);
        if (o.phase == NAV_DONE)
            break;
    }
    if (n.phase != NAV_DONE)
        printf("phase=%d lane=%d x=%.2f y=%.2f off=(%.1f,%.1f) seen=%d\n", n.phase, n.lane, x, y, n.ox,
               n.oy, n.opening_seen);
    CHECK(visited == 127 && picked && n.phase == NAV_DONE && y + c.body_width * .5f < 0);
    CHECK(!lose_edge || missing_since >= 0);
    printf("seven lanes + original gate passed in %.2f s (%s)\n", j * .01,
           lose_edge ? "540 ms ridge-edge dropout" : "ideal synthetic motion");
    return 0;
}
/* Oblique optical rays from the four windows against independent finite wall
   segments. The ground truth pose stays outside the controller's odometry. */
static float segment_hit(float x,float y,float dx,float dy,bool vertical,
                         float at,float low,float high){
    float v=vertical?dx:dy;
    if(fabs(v)<1.e-6)return 1.e6f;
    float t=(at-(vertical?x:y))/v;
    float q=(vertical?y:x)+t*(vertical?dy:dx);
    return t>0 && q>=low && q<=high?t:1.e6f;
}
static float field_beam(float x,float y,float dx,float dy){
    float r=segment_hit(x,y,dx,dy,true,0,0,4600);
    r=minf_local(r,segment_hit(x,y,dx,dy,true,3000,0,4600));
    r=minf_local(r,segment_hit(x,y,dx,dy,false,0,400,3000));
    r=minf_local(r,segment_hit(x,y,dx,dy,false,4600,0,3000));
    for(int i=0;i<6;i++){
        float a=i==3?600.f:400.f,b=3000-a, low=400.f+700.f*i,high=low+300;
        r=minf_local(r,segment_hit(x,y,dx,dy,true,a,low,high));
        r=minf_local(r,segment_hit(x,y,dx,dy,true,b,low,high));
        r=minf_local(r,segment_hit(x,y,dx,dy,false,low,a,b));
        r=minf_local(r,segment_hit(x,y,dx,dy,false,high,a,b));
    }
    return r;
}
typedef struct {
    float x, y, cos_yaw, sin_yaw;
} FieldPose;

static NavRange sample_beam(const NavConfig *c, const FieldPose *pose, unsigned sensor,
                            uint32_t sampled_ms) {
    static const float body_x[] = {1, -1, 0, 0};
    static const float body_y[] = {0, 0, 1, -1};
    float dx = pose->cos_yaw * body_x[sensor] - pose->sin_yaw * body_y[sensor];
    float dy = pose->sin_yaw * body_x[sensor] + pose->cos_yaw * body_y[sensor];
    float x = pose->x + c->sensor_offset[sensor] * dx;
    float y = pose->y + c->sensor_offset[sensor] * dy;
    float distance = field_beam(x, y, dx, dy);
    NavRange reading;
    reading.kind = distance > 2600 ? NAV_NO_RETURN : NAV_HIT;
    reading.mm = distance > 2600 ? 0 : distance;
    reading.stamp_ms = sampled_ms;
    return reading;
}

static int disturbed_course(bool delayed_ranges) {
    Nav n;NavConfig c=nav_default_config(),envelope=c;NavOutput o;NavInput in={0};
    float x=200,y=-500,encx=x,ency=y,yaw=1.6f;
    bool bump=false;unsigned visited=0,step;
    enum { POSE_COUNT = 11 }; /* Current pose and the previous 100 ms of ground truth. */
    FieldPose truth[POSE_COUNT];
    const unsigned delay_ticks[NAV_SENSOR_COUNT] = {10, 8, 6, 4};
    CHECK(nav_start(&n,&c,0));in.odom_ok=in.yaw_ok=true;
    for(step=0;step<26000;step++){
        if(!bump && n.phase==NAV_ROW && n.lane==3 && x<1700) {yaw-=2.f;bump=true;}
        float angle=yaw*.01745329252f,ca=(float)cos(angle),sa=(float)sin(angle);
        in.now_ms = step * 10;
        in.yaw_deg = yaw;
        in.odom_age_ms = delayed_ranges ? step % 4 * 10 : 0;
        if (!in.odom_age_ms) {
            in.x_mm = encx;
            in.y_mm = ency;
            in.odom_field_yaw_deg = yaw;
        }
        FieldPose *current = &truth[step % POSE_COUNT];
        current->x = x;
        current->y = y;
        current->cos_yaw = ca;
        current->sin_yaw = sa;
        for (unsigned i = 0; i < NAV_SENSOR_COUNT; i++) {
            unsigned age = delayed_ranges ? delay_ticks[i] : 0;
            unsigned phase = delayed_ranges ? i : 0;
            if (step < age || (step - age) % 4 != phase)
                continue;
            unsigned sampled = step - age;
            in.range[i] = sample_beam(&c, &truth[sampled % POSE_COUNT], i, sampled * 10);
        }
        nav_step(&n,&c,&in,false,true,&o);
        if(n.phase==NAV_ROW)visited|=1U<<n.lane;
        float fx=ca*o.vx_mm_s-sa*o.vy_mm_s,fy=sa*o.vx_mm_s+ca*o.vy_mm_s;
        bool patch=(x>750 && x<2000 && (n.lane==1 || n.lane==4));
        x+=fx*.01f*(patch?.985f:1);y+=fy*.01f*.993f; /* floor displacement */
        encx+=fx*.01f;ency+=fy*.01f;                   /* motor shaft odometry */
        yaw+=o.omega_dps*.01f;in.yaw_rate_dps=o.omega_dps;
        wheel_feedback(&c, &o, &in);
        envelope.body_length=(float)(fabs(ca)*c.body_length+fabs(sa)*c.body_width);
        envelope.body_width=(float)(fabs(sa)*c.body_length+fabs(ca)*c.body_width);
        CHECK(geometry(&envelope,x,y)==0);
        if(n.phase==NAV_DONE)break;
    }
    if(n.phase!=NAV_DONE)printf("disturbed stopped phase=%d lane=%d x=%.1f y=%.1f est=(%.1f %.1f) yaw=%.3f blocked=%d cmd=(%.2f %.2f) ranges=%d%d%d%d\n",
                                n.phase,n.lane,x,y,o.x_mm,o.y_mm,yaw,o.blocked,o.vx_mm_s,o.vy_mm_s,in.range[0].kind,in.range[1].kind,in.range[2].kind,in.range[3].kind);
    CHECK(bump && visited==127 && n.phase==NAV_DONE && y+envelope.body_width/2<0);
    printf("disturbed route %.2f s; biased encoders, two yaw perturbations, %s\n",step*.01,
           delayed_ranges?"staggered 25 Hz rays delivered 40-100 ms late":"25 Hz rays");
    return 0;
}
static int wheel_limit_braking(void) {
    NavConfig c = nav_default_config();
    Nav n;
    NavInput in = {0};
    NavOutput out;
    c.max_rpm = 20;
    const float mm_s_per_rpm = 3.14159265f * c.wheel_diameter / 60.f;
    CHECK(nav_start(&n, &c, 0));
    n.phase = NAV_ROW;
    in.odom_ok = in.yaw_ok = true;
    in.x_mm = 1300;
    in.y_mm = 200;
    for (unsigned i = 0; i < 120; i++) {
        in.now_ms += 10;
        ranges(&c, &in, in.x_mm, in.y_mm);
        nav_step(&n, &c, &in, false, true, &out);
    }
    CHECK(fabs(out.rpm[NAV_FL] - c.max_rpm) < .001f);
    float attainable = c.max_rpm * mm_s_per_rpm;
    CHECK(fabs(out.vx_mm_s - attainable) < .001f);
    in.now_ms += 10;
    nav_step(&n, &c, &in, true, true, &out);
    CHECK(fabs(out.rpm[NAV_FL] * mm_s_per_rpm - (attainable - .01f * c.brake)) < .001f);
    /* A heading correction competes for wheel speed during translation. */
    in.yaw_deg = 2;
    in.now_ms += 10;
    nav_step(&n, &c, &in, false, true, &out);
    float *w = out.rpm;
    float vx = (w[NAV_FL] + w[NAV_FR] + w[NAV_RL] + w[NAV_RR]) * mm_s_per_rpm / 4;
    float vy = (-w[NAV_FL] + w[NAV_FR] + w[NAV_RL] - w[NAV_RR]) * mm_s_per_rpm / 4;
    float turn = (-w[NAV_FL] + w[NAV_FR] - w[NAV_RL] + w[NAV_RR]) * mm_s_per_rpm / 4;
    CHECK(fabs(vx - n.cmd_x) < .001f && fabs(vy - n.cmd_y) < .001f);
    CHECK(out.omega_dps < 0 && fabs(turn * (180.f / 3.14159265f) / c.k_mm - out.omega_dps) < .001f);
    return 0;
}
/* Odometry arrives in 40 ms groups, control ticks at 10 ms, and the ranges
   describe older positions. Stop midway so instantaneous speed cannot be used
   to reconstruct a sample that was taken before the stop. */
static int delayed_wall_localization(int direction, bool sideways, float encoder_bias) {
    NavConfig c = nav_default_config();
    Nav n;
    NavInput in = {0};
    NavOutput out;
    const uint32_t start = UINT32_MAX - 250U;
    CHECK(nav_start(&n, &c, 0));
    n.phase = NAV_ROW;
    n.dir = direction;
    in.odom_ok = in.yaw_ok = true;
    for (int t = 0; t <= 2400; t += 10) {
        int odom_t = t / 40 * 40;
        float motion = (float)(odom_t < 400 ? odom_t : 400) * direction;
        float start_x = direction > 0 ? 2530.f : 470.f;
        in.now_ms = start + (uint32_t)t;
        in.odom_age_ms = (uint32_t)(t - odom_t);
        in.x_mm = sideways ? 1500.f : start_x + .28f * motion + encoder_bias;
        in.y_mm = sideways ? 200.f + .10f * motion + encoder_bias : 200.f;
        for (int i = 0; i < NAV_SENSOR_COUNT; i++) {
            int age = i == NAV_LEFT ? 130 : (i == NAV_RIGHT ? 10 : 90);
            int sample = t < age ? 0 : t - age;
            float travel = (float)(sample < 400 ? sample : 400) * direction;
            float x = sideways ? 1500.f : start_x + .28f * travel;
            float y = sideways ? 200.f + .10f * travel : 200.f;
            float mm = ray(&c, x, y, i);
            in.range[i].kind = mm > 2600 ? NAV_NO_RETURN : NAV_HIT;
            in.range[i].mm = mm;
            in.range[i].stamp_ms = start + (uint32_t)sample;
        }
        nav_step(&n, &c, &in, true, true, &out);
        if (encoder_bias == 0)
            CHECK(fabs(n.ox) < .02 && fabs(n.oy) < .02);
    }
    CHECK(fabs((sideways ? n.oy : n.ox) + encoder_bias) < .8);
    return 0;
}
static int delayed_ridge_opening(bool outbound) {
    NavConfig c = nav_default_config();
    Nav n;
    NavInput in = {0};
    NavOutput out;
    CHECK(nav_start(&n, &c, 0));
    n.phase = outbound ? NAV_SHIFT : NAV_RETURN_SIDE;
    in.odom_ok = in.yaw_ok = true;
    for (int t = 0; t <= 650; t += 10) {
        int sampled = t > 100 ? t - 100 : 0;
        float start_y = outbound ? 650.f : 450.f;
        float speed = outbound ? .1f : -.1f;
        in.now_ms = (uint32_t)t;
        in.x_mm = 2800;
        in.y_mm = start_y + speed * t;
        ranges(&c, &in, 2800, start_y + speed * sampled);
        for (int i = 0; i < NAV_SENSOR_COUNT; i++)
            in.range[i].stamp_ms = (uint32_t)sampled;
        nav_step(&n, &c, &in, true, true, &out);
        if (n.opening_seen)
            break;
    }
    CHECK(n.opening_seen);
    /* One millimetre beyond the edge when the ray clears, 11 mm at receipt. */
    CHECK(fabs(n.oy - (outbound ? -.35f : .35f)) < .02f);
    return 0;
}
int main(void) {
    NavConfig c = nav_default_config(), bad = c;
    Nav n;
    NavInput in = {0};
    NavOutput o;
    float wheels[4], travel[4] = {-20, 20, 20, -20};
    NavOdom od;
    bad.body_width = 410;
    CHECK(!nav_config_ok(&bad));
    CHECK(nav_config_ok(&c));
    CHECK(wheel_limit_braking() == 0);
    nav_mix(&c, 0, 100, 0, wheels);
    CHECK(wheels[0] < 0 && wheels[1] > 0 && wheels[2] > 0 && wheels[3] < 0);
    nav_odom_start(&od, &c, 0);
    nav_odometry_step(&od, travel, 0);
    CHECK(fabs(od.y_mm + 480) < .01);
    CHECK(nav_start(&n, &c, 179));
    n.phase = NAV_ROW;
    in.x_mm = 1300;
    in.y_mm = 200;
    in.yaw_ok = in.odom_ok = true;
    in.yaw_deg = -179;
    ranges(&c, &in, 1300, 200);
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.omega_dps < 0 && o.vx_mm_s > 0);
    in.range[NAV_FRONT].kind = NAV_UNKNOWN;
    in.now_ms = 10;
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.blocked && o.vx_mm_s == 0);
    ranges(&c, &in, 1300, 200);
    in.range[NAV_FRONT].mm = 8;
    in.now_ms = 20;
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.blocked && o.vx_mm_s == 0);
    in.now_ms = 1000;
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.blocked && o.omega_dps == 0);
    for (int i = 0; i < NAV_WHEEL_COUNT; i++) CHECK(o.rpm[i] == 0); /* stale ranges */
    for (int i = 0; i < NAV_SENSOR_COUNT; i++) {
        in.range[i].kind = NAV_UNKNOWN;
        in.range[i].stamp_ms = in.now_ms;
    }
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.blocked && o.omega_dps == 0);
    for (int i = 0; i < NAV_WHEEL_COUNT; i++) CHECK(o.rpm[i] == 0);
    ranges(&c, &in, 1300, 200);
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(!o.blocked && o.omega_dps < 0); /* live ranges restore yaw correction */
    in.yaw_deg = 179;
    in.x_mm = 2800;
    ranges(&c, &in, 2800, 200);
    in.range[NAV_FRONT].kind = NAV_UNKNOWN;
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(n.phase == NAV_ROW && o.blocked);
    ranges(&c, &in, 2800, 200);
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(n.phase == NAV_SHIFT);
    in.y_mm = 900;
    ranges(&c, &in, 2800, 900);
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(n.phase == NAV_SHIFT && o.blocked); /* wheel teleport alone cannot invent entrance */
    in.y_mm = 550;
    ranges(&c, &in, 2800, 550);
    nav_step(&n, &c, &in, false, true, &o); /* now observe the ridge */
    in.y_mm = 900;
    ranges(&c, &in, 2800, 900);
    in.range[NAV_FRONT].kind = NAV_UNKNOWN;
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(n.phase == NAV_SHIFT && o.blocked); /* late opening alone is insufficient */
    ranges(&c, &in, 2800, 900);
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(n.phase == NAV_ROW && n.lane == 1 && n.oy == 0);
    in.x_mm = 1500;
    n.phase = NAV_ROW;
    in.yaw_ok = false;
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.blocked && o.rpm[0] == 0);
    CHECK(nav_start(&n, &c, 0));
    n.phase = NAV_SHIFT;
    n.cmd_x = 60;
    n.cmd_y = 80;
    in.x_mm = 2870;
    in.y_mm = 500;
    in.yaw_deg = 5;
    in.yaw_ok = true;
    ranges(&c, &in, 2870, 500);
    in.range[NAV_LEFT].kind = NAV_UNKNOWN;
    nav_step(&n, &c, &in, false, true, &o);
    /* Forward map clearance already zero; denying body-left must not recreate +field-X. */
    CHECK(.9961947 * o.vx_mm_s - .0871557 * o.vy_mm_s <= .001);
    n.phase = NAV_ROW;
    CHECK(nav_pick_offset_limit(&c) == 30 && !nav_pick_pose(&n, &c, 1500, 31));
    CHECK(nav_pick_pose(&n, &c, 1500, 30));
    in.x_mm = 1500;
    in.y_mm = 230;
    in.yaw_deg = 0;
    ranges(&c, &in, 1500, 230);
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.pick_ready);
    in.range[NAV_LEFT].kind = NAV_UNKNOWN;
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(!o.pick_ready);
    nav_pick_done(&n);
    in.now_ms += 10;
    ranges(&c, &in, 1500, 230);
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.vy_mm_s < 0); /* recenter */
    CHECK(nav_start(&n, &c, 0));
    in.x_mm = 200;
    in.y_mm = -500;
    in.yaw_deg = 0;
    in.now_ms += 10;
    ranges(&c, &in, 200, -500);
    CHECK(in.range[NAV_LEFT].kind == NAV_NO_RETURN && in.range[NAV_RIGHT].kind == NAV_NO_RETURN &&
          in.range[NAV_FRONT].kind == NAV_NO_RETURN && in.range[NAV_REAR].kind == NAV_NO_RETURN);
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.vy_mm_s > 0 && o.vy_mm_s <= c.open_speed);
    in.range[NAV_LEFT].kind = NAV_UNKNOWN;
    in.now_ms += 10;
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.blocked && o.vy_mm_s == 0);
    n.phase = NAV_ROW;
    in.x_mm = 2700;
    in.y_mm = 200;
    in.now_ms += 10;
    ranges(&c, &in, 2700, 200);
    in.range[NAV_FRONT].kind = NAV_NO_RETURN;
    in.range[NAV_FRONT].mm = 0;
    nav_step(&n, &c, &in, false, true, &o);
    CHECK(o.blocked && o.vx_mm_s == 0);
    CHECK(mission(false) == 0);
    CHECK(mission(true) == 0);
    CHECK(delayed_ridge_opening(true) == 0);
    CHECK(delayed_ridge_opening(false) == 0);
    for (int dir = -1; dir <= 1; dir += 2) {
        CHECK(delayed_wall_localization(dir, false, 0) == 0);
        CHECK(delayed_wall_localization(dir, true, 0) == 0);
        CHECK(delayed_wall_localization(dir, false, 20) == 0);
        CHECK(delayed_wall_localization(dir, true, 20) == 0);
    }
    CHECK(disturbed_course(false)==0);
    CHECK(disturbed_course(true)==0);
    puts("nav tests passed");
    return 0;
}
