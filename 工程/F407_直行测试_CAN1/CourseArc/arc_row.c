#include "arc_row.h"
#include <math.h>

enum { MAX_AGE_MS=200, EXPOSE_MS=50, CRUISE=550, END_GAP=65 };

static float limit(float v,float low,float high) {
    return fminf(fmaxf(v,low),high);
}
static bool fresh(const NavRange *ray,uint32_t now) {
    return ray->kind==NAV_HIT && ray->mm>0 && now-ray->stamp_ms<=MAX_AGE_MS;
}
static float exposure_age(const NavRange *ray,uint32_t now) {
    return (now-ray->stamp_ms+EXPOSE_MS)*.001f;
}
/* Time includes sensor and drive response as well as ramping into braking. */
static float brake_speed(float distance) {
    const float decel=760.f, reserve=decel*.32f;
    return sqrtf(reserve*reserve+2.f*decel*fmaxf(0.f,distance))-reserve;
}
static void ramp(float *speed,float *accel,float goal,float up,float down,float jerk,float dt) {
    if (dt<=0.f) return;
    float error=goal-*speed;
    float target=copysignf(sqrtf(2.f*jerk*fabsf(error)),error);
    target=limit(target,-down,up);
    *accel+=limit(target-*accel,-jerk*dt,jerk*dt);
    float step=*accel*dt;
    if (error*step>=0.f && fabsf(step)>=fabsf(error)) {
        *speed=goal; *accel=0.f;
    } else *speed+=step;
}

void arc_row_begin(ArcRow *row,float initial_right_speed,float right_end_coord,
                   float forward_at_handoff) {
    *row=(ArcRow){0};
    row->speed=limit(initial_right_speed,0.f,CRUISE);
    row->nominal_end=right_end_coord;
    row->forward_origin=forward_at_handoff;
    row->half_gap=75.f;
    row->reason="ROW RIGHT";
}

/* Positive rate is approach towards this window. Differentiate only distinct
   captures; do not differentiate held samples at the faster control tick. */
static float face_now(ArcRowFace *face,const NavRange *ray,uint32_t now,float projected_v) {
    if (!fresh(ray,now)) return 300.f;
    if (!face->initialized || ray->stamp_ms!=face->stamp) {
        uint32_t period=ray->stamp_ms-face->stamp;
        if (face->initialized && period>=12 && period<=MAX_AGE_MS &&
            face->mm<165.f && ray->mm<165.f) {
            float optical=limit(1000.f*(face->mm-ray->mm)/period,-260.f,260.f);
            face->towards+=(optical-face->towards)*period/(90.f+period);
        } else face->towards=projected_v;
        face->stamp=ray->stamp_ms; face->mm=ray->mm; face->initialized=true;
    }
    return ray->mm-(.8f*face->towards+.2f*projected_v)*exposure_age(ray,now);
}
static float side_trim(ArcRow *row,const NavRange rays[4],uint32_t now,
                       float forward,float vf,float dt,bool docking) {
    const NavRange *front=&rays[NAV_FRONT], *back=&rays[NAV_REAR];
    float f=face_now(&row->faces[0],front,now,vf);
    float b=face_now(&row->faces[1],back,now,-vf);
    float wf=limit((180.f-f)/45.f,0,1), wb=limit((180.f-b)/45.f,0,1);
    float optic=(wf*row->faces[0].towards-wb*row->faces[1].towards)/fmaxf(wf+wb,1.f);
    float observed_v=wf+wb>.5f ? .8f*optic+.2f*vf : vf;
    row->forward_rate+=(observed_v-row->forward_rate)*dt/(.075f+dt);
    float total=f+b;
    float pair=wf*wb*limit((245.f-total)/35.f,0,1)*limit((total-65.f)/30.f,0,1);
    row->half_gap+=pair*(limit(total*.5f,48.f,95.f)-row->half_gap)*dt/(.70f+dt);
    float single=wf*(f-75.f)+(1.f-wf)*wb*(row->half_gap-b);
    float anchor=row->forward_origin-forward;
    float observed=pair*.5f*(f-b)+(1.f-pair)*(single+(1.f-wf)*(1.f-wb)*anchor);
    if (wf>0 || wb>0)
        row->forward_origin+=(forward+limit(observed,-60,60)-row->forward_origin)*dt/(.25f+dt);
    row->gap_mm+=(limit(observed,-70,70)-row->gap_mm)*dt/(.20f+dt);
    float err=copysignf(fmaxf(0,fabsf(row->gap_mm)-10.f),row->gap_mm);
    float target=limit(.95f*err-.52f*row->forward_rate,-28.f,28.f);
    float fp=f-.17f*fmaxf(0.f,row->forward_rate), bp=b-.17f*fmaxf(0.f,-row->forward_rate);
    if (fp<42.f && f+6.f<b) target=fminf(target,-limit(1.65f*(42.f-fp),0,64));
    if (bp<42.f && b+6.f<f) target=fmaxf(target,limit(1.65f*(42.f-bp),0,64));
    bool no_faces=!fresh(front,now) && !fresh(back,now);
    if (fresh(front,now)) {
        if (front->mm<18.f) row->flank_hold|=1u;
        else if (fp>35.f) row->flank_hold&=~1u;
    }
    if (fresh(back,now)) {
        if (back->mm<18.f) row->flank_hold|=2u;
        else if (bp>35.f) row->flank_hold&=~2u;
    }
    if (((row->flank_hold&1u) && !fresh(front,now)) ||
        ((row->flank_hold&2u) && !fresh(back,now))) target=0;
    if (no_faces || (f<20.f && b<20.f)) {
        row->forward_trim=0.f; row->trim_accel=0.f; return 0.f;
    }
    if (docking && !row->flank_hold) target=0;
    if (row->flank_hold && row->forward_trim*target<0.f)
        row->forward_trim=row->trim_accel=0.f;
    ramp(&row->forward_trim,&row->trim_accel,target,245.f,245.f,1800.f,dt);
    if (row->flank_hold) return 0;
    return 100.f+450.f*limit((fminf(fp,bp)-24.f)/38.f,0,1);
}

static void observe_right(ArcRow *row,const NavRange *ray,uint32_t now,float right,float vr) {
    if (ray->stamp_ms==row->right_stamp) return;
    uint32_t interval=ray->stamp_ms-row->right_stamp;
    row->right_stamp=ray->stamp_ms;
    if (!fresh(ray,now)) {
        row->previous_valid=false; row->near_frames=0; row->far_frames=0;
        return;
    }
    float pos=right-vr*exposure_age(ray,now);
    float end=pos+ray->mm-END_GAP;
    row->last_seen_at=pos;
    bool contiguous=row->previous_valid && interval<=MAX_AGE_MS;
    bool pair=contiguous && fabsf(end-row->previous_end)<65.f;
    bool far=ray->mm>400.f;
    row->far_frames=far ? (contiguous && row->far_frames ? 2u : 1u) : 0u;
    row->near_frames=fabsf(ray->mm-END_GAP)<=5.f ?
                     (pair && row->near_frames ? 2u : 1u) : 0u;

    float travelled=pos-row->reference_pos;
    if (!row->reference_valid || travelled>=85.f) {
        if (row->reference_valid && contiguous) {
            float drop=row->reference_ray-ray->mm;
            if (drop>.40f*travelled && drop<1.65f*travelled) {
                row->tracking=true; row->tracked_at=pos;
            }
        }
        row->reference_valid=true;
        row->reference_pos=pos; row->reference_ray=ray->mm;
    }
    bool approach=row->tracking && pos-row->tracked_at<210.f;
    bool plausible=end>=row->nominal_end-470.f && end<=row->nominal_end+850.f;
    if (pair && ray->mm<450.f && approach && plausible) row->terminal=true;
    if (!row->terminal && row->far_frames>=2) row->close_barrier=false;

    /* Long returns are only proof of clear travel immediately ahead. Mid-row
       returns do not become a destination or overwrite an acquired end wall. */
    if (!row->terminal && !row->close_barrier && (row->far_frames>=2 || pair))
        row->free_until=pos+limit(ray->mm-END_GAP,0,720);
    if (pair && (row->terminal || (ray->mm<370.f && row->previous_range<400.f))) {
        if (!row->close_barrier) row->sensed_end=.5f*(end+row->previous_end);
        row->close_barrier=true;
    }
    if (row->close_barrier && pair && (ray->mm<400.f || fabsf(end-row->sensed_end)<80.f)) {
        float fix=.5f*(end+row->previous_end);
        row->sensed_end+=limit(.55f*(fix-row->sensed_end),-24.f,24.f);
    }
    /* Recover after a dropout at the end: two close frames plus a previously
       established approach/short-range barrier remain meaningful at standstill. */
    if (row->near_frames>=2 && row->close_barrier && plausible &&
        fabsf(row->sensed_end-end)<24.f) row->terminal=true;
    row->previous_valid=true; row->previous_end=end; row->previous_range=ray->mm;
}

bool arc_row_tick(ArcRow *row,const NavInput *in,const NavRange rays[4],
                  float right,float forward,float measured_right,float measured_fwd,
                  float dt,float *cmd_right,float *cmd_fwd) {
    const NavRange *ray=&rays[NAV_RIGHT];
    uint32_t now=in->now_ms;
    float od_age=in->odom_age_ms*.001f;
    right+=measured_right*od_age;
    forward+=measured_fwd*od_age;
    dt=limit(dt,0,.05f);
    if (!row->initialized) {
        row->initialized=true; row->free_until=right+140.f; row->last_seen_at=right;
        row->forward_rate=measured_fwd;
    }
    observe_right(row,ray,now,right,measured_right);
    /* Once the map becomes uncertain, continue at a bounded search speed with
       recent clearance. Never extend the search simply because time elapsed. */
    float hard_end=row->nominal_end+850.f;
    float search=CRUISE-245.f*limit((right-row->nominal_end+130.f)/310.f,0,1);
    float end=row->close_barrier ? row->sensed_end : row->free_until;
    bool live=fresh(ray,now);
    if (!live) end=fminf(end,row->last_seen_at+220.f);
    float remaining=fminf(end,hard_end)-right;
    float goal=fminf(search,brake_speed(remaining));
    row->reason=goal>=CRUISE-.5f ? "ROW RIGHT" :
                (row->close_barrier ? "ROW RIGHT BRAKE" :
                 (goal<1.f ? "WAIT RIGHT RANGE" : "ROW RIGHT SEARCH"));
    if (row->terminal && row->close_barrier && live &&
        fabsf(ray->mm-END_GAP)<44.f && fabsf(remaining)<38.f) {
        /* At docking speeds live range is more accurate than Mecanum odometry. */
        float gap=ray->mm-END_GAP-measured_right*exposure_age(ray,now);
        goal=limit(2.5f*gap,-34.f,75.f); row->reason="ROW SET GAP";
        if (right>=hard_end) goal=fminf(goal,0);
    }
    bool at_wall=row->terminal && live && row->near_frames>=2 &&
                 fabsf(ray->mm-END_GAP-measured_right*exposure_age(ray,now))<=6.f;
    if (at_wall) { goal=0; row->reason="ROW AT WALL"; }
    float flank_limit=side_trim(row,rays,now,forward,measured_fwd,dt,at_wall);
    goal=limit(goal,-flank_limit,flank_limit);
    if (live && ray->mm<18.f) {
        goal=fminf(goal,0.f);
        if (row->speed>0.f) row->speed=row->right_accel=0.f;
        row->reason="ROW RIGHT OBSTACLE";
    }
    if (flank_limit==0.f) {
        row->reason=row->flank_hold ? "ROW SIDE CLEARANCE" : "WAIT ROW FLANK";
        row->speed=0.f; row->right_accel=0.f;
    }
    ramp(&row->speed,&row->right_accel,goal,680.f,820.f,5500.f,dt);
    *cmd_right=row->speed; *cmd_fwd=row->forward_trim;
    return at_wall && flank_limit>0.f && fabsf(row->speed)<2.f && fabsf(row->forward_trim)<2.f;
}
