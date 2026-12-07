#include "nav.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
static float lo(float a, float b) { return a < b ? a : b; }
static float hi(float a, float b) { return a > b ? a : b; }
static float ab(float a) { return a < 0 ? -a : a; }
static float clip(float a, float b) { return hi(-b, lo(a, b)); }
static float angle(float a) { return (float)fmod(fmod((double)a + 180., 360.) + 360., 360.) - 180.f; }
static float rad(float a) { return a * (PI_F / 180.f); }
static bool sane(float a) { return a >= -1.e7f && a <= 1.e7f; }

bool nav_is_stopped(const NavInput *in) {
    const float stop_mm_s = 6.f;
    return in->odom_ok && in->yaw_ok && ab(in->vx_mm_s) <= stop_mm_s &&
           ab(in->vy_mm_s) <= stop_mm_s && ab(in->yaw_rate_dps) <= 2.f &&
           in->peak_wheel_mm_s >= 0.f && in->peak_wheel_mm_s <= stop_mm_s;
}

NavConfig nav_default_config(void) {
    NavConfig c = {3000, 4600, 400, 700, 400, 600,   1000, 250, 280,  75, 190, {115, 115, 120, 120},
                   280,  220,  350, 500, 15,  0.10f, 200,  180, 1800, 120};
    return c;
}
bool nav_config_ok(const NavConfig *c) {
    int i;
    if (!c || !(c->lane_width > c->body_width + 2 * c->margin &&
                c->headland > c->body_length + 2 * c->margin && c->short_headland >= c->headland &&
                c->field_x > 2 * c->short_headland && c->lane_pitch > c->lane_width &&
                ab(c->field_y - (c->lane_width + 6 * c->lane_pitch)) < 1 &&
                c->park_depth > c->body_width + 2 * c->margin &&
                c->lane_width > c->body_length + 2 * c->margin && c->body_length > 0 &&
                c->body_width > 0 && c->margin > 0 && c->wheel_diameter > 0 && c->k_mm > 0 &&
                c->max_rpm > 0 && c->cruise > 0 && c->shift_speed > 0 && c->accel > 0 && c->brake > 0 &&
                c->delay_s >= 0 && c->range_age_ms > 0 && c->open_range_mm > c->headland &&
                c->open_speed >= 0 && c->open_speed <= c->shift_speed))
        return false;
    for (i = 0; i < 4; i++)
        if (!(c->sensor_offset[i] >= 0 &&
              c->sensor_offset[i] <= (i < 2 ? c->body_length : c->body_width) / 2))
            return false;
    /* Parking centre must be reachable through the headland, even if surveyed separately. */
    return c->lane_width / 2 + c->body_length / 2 + c->margin < c->headland;
}
void nav_init(Nav *n) {
    memset(n, 0, sizeof *n);
    n->observed_ridge = -1;
}
bool nav_start(Nav *n, const NavConfig *c, float yaw_deg) {
    if (!nav_config_ok(c) || !sane(yaw_deg))
        return false;
    nav_init(n);
    n->dir = 1;
    n->target_yaw = yaw_deg;
    n->phase = NAV_ENTER;
    return true;
}
bool nav_pick_at(Nav *n, const NavConfig *c, float x) { return nav_pick_pose(n, c, x, 0); }
float nav_pick_offset_limit(const NavConfig *c) {
    return hi(0, (c->lane_width - c->body_width) / 2 - c->margin - 15);
}
bool nav_pick_pose(Nav *n, const NavConfig *c, float x, float y_offset) {
    if (n->phase != NAV_ROW || !(x >= c->headland / 2 && x <= c->field_x - c->headland / 2) ||
        !(ab(y_offset) <= nav_pick_offset_limit(c)))
        return false;
    n->picking = true;
    n->pick_x = x;
    n->pick_y_offset = y_offset;
    return true;
}
void nav_pick_done(Nav *n) {
    n->picking = false;
    n->pick_y_offset = 0;
}
void nav_odom_start(NavOdom *od, const NavConfig *c, float yaw) {
    od->x_mm = c->lane_width / 2;
    od->y_mm = -c->park_depth / 2;
    od->previous_yaw = yaw;
}
float nav_scaled_odometry_step(NavOdom *od,const float w[4],float yaw,float lateral_scale) {
    float a = rad(od->previous_yaw + 0.5f * angle(yaw - od->previous_yaw));
    float ca = (float)cos(a), sa = (float)sin(a);
    float dx = (w[NAV_FL] + w[NAV_FR] + w[NAV_RL] + w[NAV_RR]) * 0.25f;
    float dy = (-w[NAV_FL] + w[NAV_FR] + w[NAV_RL] - w[NAV_RR]) * 0.25f;
    od->x_mm += ca * dx - sa * dy*lateral_scale;
    od->y_mm += sa * dx + ca * dy*lateral_scale;
    od->previous_yaw = yaw;
    return sa*dx+ca*dy; /* Absolute wheel-based lateral delta before correction. */
}
void nav_odometry_step(NavOdom *od,const float w[4],float yaw) {
    (void)nav_scaled_odometry_step(od,w,yaw,1.f);
}
static float mix_wheels(const NavConfig *c, float vx, float vy, float omega, float rpm[4]) {
    float turn = c->k_mm * rad(omega), factor = 60.f / (PI_F * c->wheel_diameter), peak = 0;
    int i;
    rpm[NAV_FL] = vx - vy - turn;
    rpm[NAV_FR] = vx + vy + turn;
    rpm[NAV_RL] = vx + vy - turn;
    rpm[NAV_RR] = vx - vy + turn;
    for (i = 0; i < 4; i++) {
        rpm[i] *= factor;
        peak = hi(peak, ab(rpm[i]));
    }
    if (peak > c->max_rpm) {
        float scale = c->max_rpm / peak;
        for (i = 0; i < 4; i++)
            rpm[i] *= scale;
        return scale;
    }
    return 1.f;
}
void nav_mix(const NavConfig *c, float vx, float vy, float omega, float rpm[4]) {
    mix_wheels(c, vx, vy, omega, rpm);
}
static float centre_y(const NavConfig *c, int lane) { return c->lane_width / 2 + c->lane_pitch * lane; }
static bool fresh(const NavConfig *c, const NavInput *in, int i) {
    const NavRange *r = &in->range[i];
    return (r->kind == NAV_HIT || r->kind == NAV_CLEAR) && r->mm > 0 && sane(r->mm) &&
           (uint32_t)(in->now_ms - r->stamp_ms) <= c->range_age_ms;
}
static bool hit(const NavConfig *c, const NavInput *in, int i) {
    return fresh(c, in, i) && in->range[i].kind == NAV_HIT;
}
static float centre_dist(const NavConfig *c, const NavInput *in, int i, float ca) {
    return (c->sensor_offset[i] + in->range[i].mm) * ca;
}
static bool no_return(const NavConfig *c, const NavInput *in, int i) {
    return in->range[i].kind == NAV_NO_RETURN && in->now_ms - in->range[i].stamp_ms <= c->range_age_ms;
}
static bool endwall_matches(const NavConfig *c, const NavInput *in, int face, float x, float ca) {
    float expect = face == NAV_REAR ? x : c->field_x - x;
    return hit(c, in, face) && ab(centre_dist(c, in, face, ca) - expect) < 35;
}
/* Only a narrow mapped corridor with recent encoder pose and small yaw may
   use a no-target result. These conditions do not detect new dark obstacles. */
static float open_motion(const Nav *n, const NavConfig *c, const NavInput *in, int i, float x, float y,
                         float yaw, float ca) {
    if (!no_return(c, in, i) || ab(yaw) > 4 || !c->open_speed)
        return 0;
    int outer = x < c->field_x / 2 ? NAV_REAR : NAV_FRONT;
    bool wall = endwall_matches(c, in, outer, x, ca);
    float near = c->headland / 2, far = c->field_x - near;
    bool gate =
        ab(x - c->lane_width / 2) <= 25 && y >= -c->park_depth / 2 - 25 && y <= c->lane_width / 2 + 25;
    if ((n->phase == NAV_ENTER || n->phase == NAV_EXIT) && gate) {
        /* The marked launch/parking bay has no three physical outside walls. */
        if (i >= NAV_LEFT || i == NAV_FRONT || y <= 0)
            return i < 2 ? lo(25, c->open_speed) : c->open_speed;
    }
    bool transfer=n->phase==NAV_SHIFT || n->phase==NAV_RETURN_SIDE;
    bool row=n->phase==NAV_ROW || n->phase==NAV_RETURN_ROW;
    bool at_head=ab(x-near)<=30 || ab(x-far)<=30;
    if ((transfer || row) && wall && at_head && i>=NAV_LEFT) {
        float dist = i == NAV_LEFT ? c->field_y - y : (x < c->lane_width ? 1.e6f : y);
        return dist - c->sensor_offset[i] > c->open_range_mm ? (transfer?c->open_speed:lo(25,c->open_speed)) : 0;
    }
    if(transfer && wall && at_head && i<2 && i!=outer){
        for(int lane=0;lane<NAV_LANES;lane++)
            if(ab(y-centre_y(c,lane))<c->lane_width/2-20)return lo(25,c->open_speed);
    }
    if ((n->phase == NAV_ROW || n->phase == NAV_RETURN_ROW) && i < 2 &&
        ab(y - centre_y(c, n->lane)) <= nav_pick_offset_limit(c) + 20) {
        float d = (i == NAV_FRONT ? c->field_x - x : x) - c->sensor_offset[i];
        if (d <= c->open_range_mm)
            return 0;
        bool flanks = hit(c, in, NAV_LEFT) && hit(c, in, NAV_RIGHT) &&
                      ab(centre_dist(c, in, NAV_LEFT, ca) + centre_dist(c, in, NAV_RIGHT, ca) -
                         c->lane_width) < 45;
        return (flanks ||
                (wall && (x < c->short_headland + 100 || x > c->field_x - c->short_headland - 100)))
                   ? c->open_speed
                   : 0;
    }
    return 0;
}
static void remember_pose(Nav *n, const NavPoseSample *now, uint32_t max_age) {
    unsigned last = (n->pose_next + NAV_POSE_SAMPLES - 1U) % NAV_POSE_SAMPLES;
    uint32_t elapsed = now->stamp_ms - n->poses[last].stamp_ms;
    if (elapsed > max_age)
        n->pose_count = 0;
    /* Retain the full admissible range age even if the control loop runs faster. */
    uint32_t spacing = 1U + (max_age - 1U) / (NAV_POSE_SAMPLES - 2U);
    if (n->pose_count && elapsed < spacing)
        return;
    n->poses[n->pose_next] = *now;
    n->pose_next = (n->pose_next + 1U) % NAV_POSE_SAMPLES;
    if (n->pose_count < NAV_POSE_SAMPLES)
        n->pose_count++;
}

/* Interpolate across actual wheel displacement, including a stop or reversal.
   Times use unsigned ages so HAL_GetTick rollover does not change the order. */
static bool pose_at(const Nav *n, const NavPoseSample *now, uint32_t stamp, NavPoseSample *out) {
    uint32_t wanted = now->stamp_ms - stamp, newer_age = 0;
    const NavPoseSample *newer = now;
    if (!wanted) {
        *out = *now;
        return true;
    }
    for (unsigned k = 1; k <= n->pose_count; k++) {
        const NavPoseSample *older = &n->poses[(n->pose_next + NAV_POSE_SAMPLES - k) % NAV_POSE_SAMPLES];
        uint32_t older_age = now->stamp_ms - older->stamp_ms;
        if (older_age >= wanted) {
            float f = (float)(wanted - newer_age) / (float)(older_age - newer_age);
            out->stamp_ms = stamp;
            out->x = newer->x + f * (older->x - newer->x);
            out->y = newer->y + f * (older->y - newer->y);
            out->yaw = angle(newer->yaw + f * angle(older->yaw - newer->yaw));
            return true;
        }
        newer = older;
        newer_age = older_age;
    }
    return false;
}

static void localize(Nav *n, const NavConfig *c, const NavInput *in, const NavPoseSample *now, float dt) {
    NavPoseSample p;
    float gain = lo(1.f, dt * 4), lane = centre_y(c, n->lane);
    int face = now->x + n->ox < c->field_x / 2 ? NAV_REAR : NAV_FRONT;
    if (hit(c, in, face) && pose_at(n, now, in->range[face].stamp_ms, &p) && ab(p.yaw) <= 5) {
        float px = p.x + n->ox;
        bool near_wall = face == NAV_REAR ? px < c->headland + 100 : px > c->field_x - c->headland - 100;
        if (near_wall && p.y + n->oy > c->margin) {
            float wall = centre_dist(c, in, face, (float)cos(rad(p.yaw)));
            float err = (face == NAV_REAR ? wall : c->field_x - wall) - px;
            if (ab(err) < 70)
                n->ox += clip(gain * err, 2);
        }
    }
    if (n->phase == NAV_ROW || n->phase == NAV_RETURN_ROW) {
        float residual[2];
        for (int i = NAV_LEFT; i <= NAV_RIGHT; i++) {
            if (!hit(c, in, i) || !pose_at(n, now, in->range[i].stamp_ms, &p) || ab(p.yaw) > 5)
                return;
            float px = p.x + n->ox;
            if (px <= c->short_headland + 60 || px >= c->field_x - c->short_headland - 60)
                return;
            float wall = centre_dist(c, in, i, (float)cos(rad(p.yaw)));
            float measured_y = lane + (i == NAV_LEFT ? 1.f : -1.f) * (c->lane_width / 2 - wall);
            residual[i - NAV_LEFT] = measured_y - (p.y + n->oy);
        }
        float err = (residual[0] + residual[1]) / 2;
        if (ab(residual[0] - residual[1]) < 45 && ab(err) < 65)
            n->oy += clip(gain * err, 2);
    }
}
static void waypoint(const Nav *n, const NavConfig *c, float *x, float *y) {
    float near = c->headland / 2, far = c->field_x - near;
    *x = n->dir > 0 ? far : near;
    *y = centre_y(c, n->lane);
    switch (n->phase) {
    case NAV_ENTER:
        *x = c->lane_width / 2;
        break;
    case NAV_ROW:
        if (n->picking) {
            *x = n->pick_x;
            *y += n->pick_y_offset;
        }
        break;
    case NAV_SHIFT:
        *y = centre_y(c, n->lane + 1);
        break;
    case NAV_RETURN_SIDE:
        *x = far;
        *y = centre_y(c, 0);
        break;
    case NAV_RETURN_ROW:
        *x = c->lane_width / 2;
        *y = centre_y(c, 0);
        break;
    case NAV_EXIT:
        *x = c->lane_width / 2;
        *y = -c->park_depth / 2;
        break;
    default:
        break;
    }
}
/* In the headland the inward-looking FRONT/REAR window alternately sees
   a ridge end and the next open lane. The shortened fourth ridge has its
   own expected range. Keep longitudinal odometry anchored at each edge,
   including the six edges on the uninterrupted return along the far side. */
static void headland_edge(Nav *n, const NavConfig *c, const NavInput *in, const NavPoseSample *now) {
    NavPoseSample sample;
    int i, s = now->x + n->ox < c->field_x / 2 ? NAV_FRONT : NAV_REAR;
    int outer = s == NAV_FRONT ? NAV_REAR : NAV_FRONT;
    bool up = n->phase == NAV_SHIFT;
    if ((!up && n->phase != NAV_RETURN_SIDE) ||
        !pose_at(n, now, in->range[s].stamp_ms, &sample) || ab(sample.yaw) >= 5)
        return;
    float x = sample.x + n->ox, y = sample.y + n->oy, ca = (float)cos(rad(sample.yaw));
    bool outer_seen = hit(c, in, outer) && pose_at(n, now, in->range[outer].stamp_ms, &sample) &&
                      ab(sample.yaw) < 5 &&
                      endwall_matches(c, in, outer, sample.x + n->ox, (float)cos(rad(sample.yaw)));
    bool open_ray = no_return(c, in, s) && c->open_speed > 0 &&
                    (s == NAV_FRONT ? c->field_x - x : x) - c->sensor_offset[s] > c->open_range_mm &&
                    outer_seen;
    if (!fresh(c, in, s) && !open_ray)
        return;
    for (i = 0; i < NAV_LANES - 1; i++) {
        float bottom = centre_y(c, i) + c->lane_width / 2, top = centre_y(c, i + 1) - c->lane_width / 2;
        float a = i == 3 ? c->short_headland : c->headland;
        float expected = s == NAV_FRONT ? a - x : x - (c->field_x - a);
        float z = centre_dist(c, in, s, ca);
        if (up && i != n->lane)
            continue;
        if (in->range[s].kind == NAV_HIT && ab(z - expected) < 55 && y > bottom + 25 && y < top - 25) {
            n->observed_ridge = i;
            n->opening_seen = false;
        }
        if (n->observed_ridge != i || !(z > expected + 160 || open_ray))
            continue;
        float edge = up ? top : bottom;
        float beyond_edge = up ? y - edge : edge - y;
        if (ab(beyond_edge) < 60) {
            n->oy += clip(0.35f * (edge - y), 12);
        } else if (beyond_edge < 0 || beyond_edge > c->lane_width / 2 + NAV_WAYPOINT_TOL_MM ||
                   !outer_seen) {
            continue;
        }
        /* A delayed opening sample can confirm the same ridge in the near half
           of its next lane. Only an actual edge sample can correct odometry. */
        n->observed_ridge = -1;
        n->opening_seen = up || i == 0;
    }
}
static void next(Nav *n) {
    n->observed_ridge = -1;
    n->opening_seen = false;
    switch (n->phase) {
    case NAV_ENTER:
        n->phase = NAV_ROW;
        break;
    case NAV_ROW:
        n->phase = n->lane == NAV_LANES - 1 ? NAV_RETURN_SIDE : NAV_SHIFT;
        break;
    case NAV_SHIFT:
        ++n->lane;
        n->dir = -n->dir;
        n->phase = NAV_ROW;
        break;
    case NAV_RETURN_SIDE:
        n->lane = 0;
        n->dir = -1;
        n->phase = NAV_RETURN_ROW;
        break;
    case NAV_RETURN_ROW:
        n->phase = NAV_EXIT;
        break;
    case NAV_EXIT:
        n->phase = NAV_DONE;
        break;
    default:
        break;
    }
}
/* Clearance to charted physical obstacles for a rectangular swept body.
   A ridge is tested against the *full projected width* before a lateral move. */
static void map_gaps(const NavConfig *c, float x, float y, float hx, float hy, float gap[4]) {
    int i;
    gap[NAV_FRONT] = c->field_x - x - hx;
    gap[NAV_REAR] = x - hx;
    gap[NAV_LEFT] = c->field_y - y - hy;
    gap[NAV_RIGHT] = y + c->park_depth - hy;
    if (y - hy < 0)
        gap[NAV_FRONT] = lo(gap[NAV_FRONT], c->lane_width - x - hx);
    if (x + hx > c->lane_width || x - hx < 0) {
        if (y >= 0)
            gap[NAV_RIGHT] = lo(gap[NAV_RIGHT], y - hy);
        else
            gap[NAV_LEFT] = lo(gap[NAV_LEFT], -y - hy);
    }
    for (i = 0; i < NAV_LANES - 1; i++) {
        float a = i == 3 ? c->short_headland : c->headland, b = c->field_x - a;
        float bottom = centre_y(c, i) + c->lane_width / 2, top = centre_y(c, i + 1) - c->lane_width / 2;
        if (y + hy > bottom && y - hy < top) {
            if (x <= a)
                gap[NAV_FRONT] = lo(gap[NAV_FRONT], a - x - hx);
            else if (x >= b)
                gap[NAV_REAR] = lo(gap[NAV_REAR], x - hx - b);
            else {
                gap[NAV_FRONT] = 0;
                gap[NAV_REAR] = 0;
            }
        }
        if (x + hx > a && x - hx < b) {
            if (y <= bottom)
                gap[NAV_LEFT] = lo(gap[NAV_LEFT], bottom - y - hy);
            else if (y >= top)
                gap[NAV_RIGHT] = lo(gap[NAV_RIGHT], y - hy - top);
            else {
                gap[NAV_LEFT] = 0;
                gap[NAV_RIGHT] = 0;
            }
        }
    }
}
static float travel_cap(float gap, float brake, float reaction) {
    float t = brake * reaction;
    return gap > 0 ? (float)sqrt(t * t + 2 * brake * gap) - t : 0;
}
static float approach(float err, float top, float brake) {
    float v = lo(top, lo(3.f * ab(err), (float)sqrt(2.f * brake * ab(err))));
    return ab(err) <= 2 ? 0 : (err > 0 ? v : -v);
}
static float axis_scale(float v, float positive, float negative) {
    float cap = v >= 0 ? positive : negative;
    return ab(v) > cap ? cap / ab(v) : 1.f;
}
static float slew(float now, float target, float dt, const NavConfig *c) {
    bool accelerating = now * target >= 0 && ab(target) > ab(now);
    return now + clip(target - now, dt * (accelerating ? c->accel : c->brake));
}
static bool wall_at_end(const Nav *n, const NavConfig *c, const NavInput *in, float x, float ca) {
    int i = x < c->field_x / 2 ? NAV_REAR : NAV_FRONT;
    float expected = i == NAV_REAR ? x : c->field_x - x;
    if (n->phase != NAV_ROW && n->phase != NAV_RETURN_ROW)
        return true;
    if (n->picking)
        return true;
    return hit(c, in, i) && ab(centre_dist(c, in, i, ca) - expected) < 35;
}
void nav_step(Nav *n, const NavConfig *c, const NavInput *in, bool hold, bool arms_clear,
              NavOutput *o) {
    float dt = n->clock_set ? lo((uint32_t)(in->now_ms - n->last_ms) * 0.001f, 0.05f) : 0.01f;
    float x, y, yaw, ca, sa, hx, hy, tx, ty, ex, ey, vx, vy, bx, by, omega, top, mapgap[4], cap[4],
        fieldcap[4];
    bool near_goal, any_live_range = false;
    int i;
    n->clock_set = true;
    n->last_ms = in->now_ms;
    memset(o, 0, sizeof *o);
    o->phase = n->phase;
    o->lane = n->lane;
    o->dir = n->dir;
    o->x_mm = x = in->x_mm + n->ox;
    o->y_mm = y = in->y_mm + n->oy;
    o->stopped = nav_is_stopped(in);
    if (n->phase == NAV_IDLE || n->phase == NAV_DONE)
        return;
    for (i = 0; i < NAV_SENSOR_COUNT; i++)
        any_live_range |= fresh(c, in, i) || no_return(c, in, i);
    if (!any_live_range || !in->odom_ok || !in->yaw_ok || !sane(x) || !sane(y) || !sane(in->yaw_deg) ||
        !sane(in->yaw_rate_dps) || !sane(in->vx_mm_s) || !sane(in->vy_mm_s)) {
        o->blocked = true;
        n->pose_count = 0;
        n->cmd_x = n->cmd_y = 0;
        return;
    }
    yaw = angle(in->yaw_deg - n->target_yaw);
    ca = (float)cos(rad(yaw));
    sa = (float)sin(rad(yaw));
    /* Wheel groups can be older than this control tick. Retain the actual
       timestamp so repeated ticks cannot create fictitious stationary poses. */
    NavPoseSample pose;
    pose.stamp_ms = in->now_ms - in->odom_age_ms;
    pose.x = in->x_mm;
    pose.y = in->y_mm;
    pose.yaw = in->odom_age_ms ? in->odom_field_yaw_deg : yaw;
    remember_pose(n, &pose, c->range_age_ms);
    localize(n, c, in, &pose, dt);
    headland_edge(n, c, in, &pose);
    o->x_mm = x = in->x_mm + n->ox;
    o->y_mm = y = in->y_mm + n->oy;
    waypoint(n, c, &tx, &ty);
    ex = tx - x;
    ey = ty - y;
    near_goal = ab(ex) <= NAV_WAYPOINT_TOL_MM && ab(ey) <= NAV_WAYPOINT_TOL_MM &&
                ab(yaw) <= 1.2f && o->stopped;
    if (near_goal) {
        if (n->picking && n->phase == NAV_ROW) {
            o->pick_ready = true;
            if (n->pick_y_offset != 0) {
                int side = n->pick_y_offset > 0 ? NAV_LEFT : NAV_RIGHT;
                float extent = (ab(sa) * c->body_length + ab(ca) * c->body_width) / 2;
                o->pick_ready =
                    fresh(c, in, side) && centre_dist(c, in, side, ca) - extent >= c->margin;
                o->blocked = !o->pick_ready;
            }
        } else if (!hold && arms_clear) {
            if (wall_at_end(n, c, in, x, ca) &&
                ((n->phase != NAV_SHIFT && n->phase != NAV_RETURN_SIDE) || n->opening_seen)) {
                next(n);
                o->phase = n->phase;
                o->lane = n->lane;
                o->dir = n->dir;
            } else
                o->blocked = true;
        }
        n->cmd_x = n->cmd_y = 0;
        return;
    }
    if (!arms_clear) {
        n->cmd_x = n->cmd_y = 0;
        return;
    }
    hx = 0.5f * (ab(ca) * c->body_length + ab(sa) * c->body_width);
    hy = 0.5f * (ab(sa) * c->body_length + ab(ca) * c->body_width);
    map_gaps(c, x, y, hx, hy, mapgap);
    top = (n->phase == NAV_ROW || n->phase == NAV_RETURN_ROW) ? c->cruise : c->shift_speed;
    vx = approach(ex, top, c->brake);
    vy = approach(ey, top, c->brake);
    for (i = 0; i < 4; i++) {
        float half = (i < 2 ? c->body_length : c->body_width) / 2;
        fieldcap[i] = travel_cap(mapgap[i] - c->margin, c->brake, c->delay_s);
        cap[i] = fresh(c, in, i)
                     ? travel_cap(in->range[i].mm + c->sensor_offset[i] - half - c->margin, c->brake,
                                  c->delay_s + (in->now_ms - in->range[i].stamp_ms) * 0.001f)
                     : open_motion(n, c, in, i, x, y, yaw, ca);
    }
    /* Heading error above commissioning window requires the operator to realign.
       Four centre rays alone cannot certify arbitrary swept-corner rotation. */
    if (ab(yaw) > 8) {
        o->blocked = true;
        n->cmd_x = n->cmd_y = 0;
        return;
    }
    vx = hi(-fieldcap[NAV_REAR], lo(fieldcap[NAV_FRONT], vx));
    vy = hi(-fieldcap[NAV_RIGHT], lo(fieldcap[NAV_LEFT], vy));
    bx = ca * vx + sa * vy;
    by = -sa * vx + ca * vy;
    if (hold) {
        bx = 0;
        by = 0;
    }
    if ((bx > 2 && cap[NAV_FRONT] < 1) || (bx < -2 && cap[NAV_REAR] < 1) ||
        (by > 2 && cap[NAV_LEFT] < 1) || (by < -2 && cap[NAV_RIGHT] < 1))
        o->blocked = true;
    bx = slew(n->cmd_x, bx, dt, c);
    by = slew(n->cmd_y, by, dt, c);
    /* Around a ridge end a tiny yaw creates a small transverse request even
       while a healthy transverse beam sees open sky. Remove only that small
       component. The final joint map/range envelope still applies below. */
    int face_x=bx>=0?NAV_FRONT:NAV_REAR,face_y=by>=0?NAV_LEFT:NAV_RIGHT;
    if(!cap[face_x] && no_return(c,in,face_x) && ab(bx)<=lo(20,ab(by)*.09f+1))bx=0;
    if(!cap[face_y] && no_return(c,in,face_y) && ab(by)<=lo(20,ab(bx)*.09f+1))by=0;
    /* The four field half-planes and the four sensor half-planes are in
       different frames. Shrink one vector against all eight constraints.
       Independently clipping the last two body components can create a
       forbidden velocity towards a mapped wall when yaw is nonzero. */
    vx = ca * bx - sa * by;
    vy = sa * bx + ca * by;
    float scale = lo(axis_scale(vx, fieldcap[NAV_FRONT], fieldcap[NAV_REAR]),
                     axis_scale(vy, fieldcap[NAV_LEFT], fieldcap[NAV_RIGHT]));
    scale = lo(scale, axis_scale(bx, cap[NAV_FRONT], cap[NAV_REAR]));
    scale = lo(scale, axis_scale(by, cap[NAV_LEFT], cap[NAV_RIGHT]));
    if (scale == 0 && (ab(bx) > 2 || ab(by) > 2))
        o->blocked = true;
    bx *= scale;
    by *= scale;
    omega = hold ? 0 : clip(-3.4f * yaw - 0.35f * in->yaw_rate_dps, 16);
    if (ab(yaw) < 0.15f && ab(in->yaw_rate_dps) < 0.4f)
        omega = 0;
    for (i = 0; i < 4; i++)
        if (mapgap[i] <= c->margin ||
            (hit(c, in, i) && (in->range[i].mm + c->sensor_offset[i] -
                               (i < 2 ? c->body_length : c->body_width) / 2) <= c->margin)) {
            omega = 0;
            break;
        }
    /* Start the next ramp from the body command the four wheels can deliver. */
    float wheel_scale = mix_wheels(c, bx, by, omega, o->rpm);
    n->cmd_x = o->vx_mm_s = bx * wheel_scale;
    n->cmd_y = o->vy_mm_s = by * wheel_scale;
    o->omega_dps = omega * wheel_scale;
}
