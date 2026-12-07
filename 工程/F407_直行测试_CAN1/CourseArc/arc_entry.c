#include "arc_entry.h"
#include "arc_corner.h"
#include <math.h>

enum { CRUISE=1100, ACCEL=900, BRAKE=760, EARLY_END=3850, LATE_END=4550, FRESH_MS=220 };
static float clip(float v,float lo,float hi) { return fmaxf(lo,fminf(hi,v)); }
static bool valid(const NavRange *r,uint32_t now) {
    return r->kind==NAV_HIT && r->mm>0 && now-r->stamp_ms<=FRESH_MS;
}
static float approach_limit(float d,float exit_speed) {
    float k=BRAKE*.48f, base=exit_speed+k;
    return fminf(CRUISE,sqrtf(base*base+2.f*BRAKE*fmaxf(0,d))-k);
}
static void ramp(ArcEntry *a,float goal,float dt) {
    const float jerk=6500.f;
    float error=goal-a->fwd;
    float acc=clip(copysignf(sqrtf(2.f*jerk*fabsf(error)),error),-BRAKE,ACCEL);
    a->accel+=clip(acc-a->accel,-jerk*dt,jerk*dt);
    float next=a->fwd+a->accel*dt;
    if ((a->fwd<=goal && next>=goal) || (a->fwd>=goal && next<=goal)) {
        next=goal; a->accel=0;
    }
    a->fwd=clip(next,0,CRUISE);
}
void arc_entry_begin(ArcEntry *a) {
    *a=(ArcEntry){.left_mm=-1,.reason="ENTRY"};
}
static void observe_front(ArcEntry *a,const NavInput *in,const NavRange *front,
                          float forward,float vf,float yaw) {
    if (front->stamp_ms==a->front_stamp) return;
    uint32_t gap=front->stamp_ms-a->front_stamp;
    a->front_stamp=front->stamp_ms;
    if (!valid(front,in->now_ms) || fabsf(yaw)>8.f) {
        a->candidate_count=0; a->short_count=0; return;
    }
    if (gap>FRESH_MS) { a->candidate_count=0; a->short_count=0; }
    a->short_count=front->mm<260.f ? (a->short_count<2 ? a->short_count+1 : 2) : 0;
    float p=forward-vf*((in->now_ms-front->stamp_ms)*.001f+.05f);
    float estimate=p+(front->mm+115.f)*cosf(yaw*.01745329252f)-190.f;
    /* A real wall stays fixed in odometry coordinates as the vehicle closes.
       The nuisance return stays at 0.5--0.7 m over several metres of travel. */
    if (!a->candidate_count || fabsf(estimate-a->candidate_end)>48.f) {
        a->candidate_count=1; a->candidate_end=estimate;
        a->candidate_range=front->mm; a->candidate_position=p;
    } else if (a->candidate_count<255) ++a->candidate_count;
    bool mapped=estimate>=EARLY_END && estimate<=LATE_END;
    bool closing=p-a->candidate_position>=95.f &&
                 a->candidate_range-front->mm>.60f*(p-a->candidate_position);
    bool reacquire=mapped && fabsf(vf)<130.f && front->mm<=340.f;
    bool continuing=a->have_fix && in->now_ms-a->fix_stamp<=400u &&
                    fabsf(estimate-a->observed_end)<55.f;
    if (continuing || (a->candidate_count>=3 && (closing || reacquire))) {
        a->observed_end=continuing ? a->observed_end+.4f*(estimate-a->observed_end) : estimate;
        a->have_fix=true; a->fix_stamp=front->stamp_ms;
    }
    /* Clear an expired, off-map obstacle only after a fresh group shows
       farther free space. A missing return alone does not clear it. */
    if (a->have_fix && a->observed_end<EARLY_END && in->now_ms-a->fix_stamp>400u &&
        a->candidate_count>=3 && estimate>a->observed_end+170.f && front->mm>500.f)
        a->have_fix=false;
}
bool arc_entry_tick(ArcEntry *a,const NavInput *in,const NavRange r[4],
                    float forward,float vf,float yaw,float dt) {
    uint32_t now=in->now_ms;
    dt=clip(dt,0,.05f);
    bool left=valid(&r[NAV_LEFT],now) && r[NAV_LEFT].mm<220.f;
    if (left && a->left_stamp!=r[NAV_LEFT].stamp_ms) {
        if (a->left_mm<0 || now-a->left_stamp>FRESH_MS) a->left_mm=r[NAV_LEFT].mm;
        else a->left_mm+=.60f*(r[NAV_LEFT].mm-a->left_mm);
        a->left_stamp=r[NAV_LEFT].stamp_ms;
    }
    float lateral=left ? clip(4.f*(80.f-a->left_mm),0.f,95.f) : 0;
    /* Move towards the outer wall only if the measured swept radius is
       too small. With adequate clearance keep the approach tangent straight. */
    if (left && forward>2800.f && !arc_radius(a->left_mm+4.f,yaw) && a->left_mm>90.f)
        lateral=-clip(1.5f*(a->left_mm-90.f),0.f,38.f);
    a->right+=clip(lateral-a->right,-330.f*dt,330.f*dt);
    bool left_fix=left && now-a->left_stamp<=FRESH_MS;
    a->radius=left_fix ? arc_radius(fmaxf(r[NAV_LEFT].mm,a->left_mm),yaw) : 0;
    float planning_r=a->radius>0 ? a->radius : 130.f;
    float exit_speed=fminf(250.f,sqrtf(460.f*planning_r));
    observe_front(a,in,&r[NAV_FRONT],forward,vf,yaw);
    bool fresh=a->have_fix && now-a->fix_stamp<=FRESH_MS;
    bool mapped=a->have_fix && a->observed_end>=EARLY_END && a->observed_end<=LATE_END;
    float end=(fresh && mapped) ? a->observed_end : EARLY_END;
    if (fresh && mapped) a->end_forward=end;
    float to_start=end-forward-planning_r;
    /* Reach turning speed before the tangent. v3 coasted 131 mm at 277 mm/s. */
    float goal=approach_limit(to_start-145.f,.92f*exit_speed);
    a->reason=goal>=CRUISE-.5f ? "ENTRY CRUISE" : "ENTRY APPROACH";
    if (!fresh || !mapped || !left_fix || !a->radius) {
        float blind_end=(mapped && fresh) ? end-85.f : EARLY_END-85.f;
        if (a->have_fix && !mapped && (fresh || a->observed_end-forward<350.f))
            blind_end=fminf(blind_end,a->observed_end);
        goal=fminf(goal,approach_limit(blind_end-forward,0));
        if (goal<1.f) a->reason="WAIT CORNER FIX";
    }
    bool front=valid(&r[NAV_FRONT],now);
    if (front && (!mapped || !fresh) && (r[NAV_FRONT].mm<155.f || a->short_count>=2)) {
        float room=r[NAV_FRONT].mm-75.f-fmaxf(0,vf)*((now-r[NAV_FRONT].stamp_ms)*.001f+.05f);
        goal=fminf(goal,approach_limit(room,0)); a->reason="FRONT OBSTACLE";
    }
    /* Before the opening CH7 normally sees the SIDE of the last ridge at
       ~65 mm. It becomes a rightward obstacle sensor at the actual opening. */
    const NavRange *right=&r[NAV_RIGHT];
    if (right->stamp_ms!=a->right_stamp) {
        if (right->stamp_ms-a->right_stamp>FRESH_MS) a->blocked_count=0;
        a->right_stamp=right->stamp_ms;
        bool blocked=valid(right,now) && right->mm<100.f && fresh && mapped && to_start<32.f;
        a->blocked_count=blocked ? (a->blocked_count<2 ? a->blocked_count+1 : 2) : 0;
    }
    bool right_block=valid(right,now) && a->blocked_count>=2;
    if (right_block) {
        goal=fminf(goal,approach_limit(to_start,0)); a->reason="CHECK RIGHT";
    }
    if (fresh && mapped && a->radius>0 && left_fix && !right_block &&
        front && fabsf(yaw)<=5.f && to_start<=7.f) {
        /* Refit a slightly smaller circle if the measured tangent is late. */
        float fit=fminf(a->radius,end-forward);
        if (fit>=85.f && vf>=0 && vf<=fminf(250.f,sqrtf(460.f*fit))+25.f) {
            a->radius=fit; a->reason="ENTRY TO ARC"; return true;
        }
        goal=0; a->reason="ARC SPEED OR SPACE";
    }
    if (fabsf(yaw)>7.f) { goal=0; a->reason="ALIGN"; }
    ramp(a,goal,dt);
    return false;
}

/* Odometry field X points into the field. Right is minus field Y throughout. */
int arc_route_tick(ArcRoute *a,const NavInput *in,const NavRange r[4],
                   float vf,float vr,float yaw,float dt) {
    uint32_t now=in->now_ms;
    float forward=in->x_mm+vf*(in->odom_age_ms*.001f);
    float right=-in->y_mm+vr*(in->odom_age_ms*.001f);
    a->measured_f=vf; a->measured_r=vr;
    a->peak_f=fmaxf(a->peak_f,vf); a->peak_r=fmaxf(a->peak_r,vr);
    if (fabsf(yaw)>9.f) { a->reason="HEADING"; return -1; }
    if (a->phase==0) {
        bool tangent=arc_entry_tick(&a->entry,in,r,forward,vf,yaw,dt);
        a->forward=a->entry.fwd; a->right=a->entry.right; a->reason=a->entry.reason;
        if (!tangent) return 0;
        a->wall_at_tangent=a->entry.end_forward;
        arc_begin(&a->corner,a->entry.radius,a->wall_at_tangent,right);
        a->corner.command_forward=a->forward; a->corner.command_right=a->right;
        a->corner.initialized=true;
        a->right_end=right+3000.f-(120.f+a->entry.left_mm)*cosf(yaw*.01745329252f)-(120.f+65.f);
        a->bend_ms=now; a->front_ms=r[NAV_FRONT].stamp_ms; a->phase=1;
    }
    if (a->phase==1) {
        const NavRange *front=&r[NAV_FRONT], *side=&r[NAV_RIGHT];
        float gap=(front->mm+115.f)*cosf(yaw*.01745329252f)-115.f
                  -vf*((now-front->stamp_ms+50u)*.001f);
        float observed=forward+gap-75.f;
        bool optical=valid(front,now) && fabsf(observed-a->wall_at_tangent)<65.f;
        if (front->stamp_ms!=a->front_ms) {
            if (optical && a->previous_valid && front->stamp_ms-a->front_ms<=FRESH_MS &&
                fabsf(observed-a->previous_wall)<30.f)
                a->corner.end_forward+=clip(.5f*(observed+a->previous_wall)-a->corner.end_forward,-5,5);
            a->previous_valid=optical; a->previous_wall=observed; a->front_ms=front->stamp_ms;
        }
        if ((valid(front,now) && gap<38.f) || (valid(side,now) && side->mm<40.f) ||
            now-a->bend_ms>5500u || right-a->corner.start_right>a->corner.radius+210.f) {
            a->reason="BEND CLEARANCE"; return -1;
        }
        a->reason="BEND";
        bool exit=arc_follow(&a->corner,forward,right,vf,vr,dt,&a->forward,&a->right);
        if (!exit || !optical || gap<60.f || gap>98.f) return 0;
        a->exit_front=(int)gap; a->exit_right_speed=(int)vr;
        arc_row_begin(&a->row,a->right,a->right_end,forward);
        a->row.forward_trim=a->forward; a->phase=2;
    }
    bool at_wall=arc_row_tick(&a->row,in,r,-in->y_mm,in->x_mm,vr,vf,dt,&a->right,&a->forward);
    a->reason=a->row.reason;
    return at_wall ? 1 : 0;
}
