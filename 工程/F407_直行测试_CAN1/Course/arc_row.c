#include "arc_row.h"
#include <math.h>

enum { MAX_AGE_MS=200, EXPOSE_MS=50, WALL_MIN=65 };
/* Retained field baseline: R22, lateral-20261120-212549. Both directions
   use these values; the slip prior below the caller's direction mapping
   is the only direction-specific initial calibration. */
RowTune row_tune={
    .cruise=500, .accel=650, .decel=750, .jerk=4000,
    .line_gain=850, .line_damping=360, .deadband=8,
    .yaw_p=4000, .yaw_d=760, .speed_p=160, .speed_i=80,
    .normal_accel=265, .normal_jerk=2050, .front_i=300, .flank_band=24, .left_ff=60
};
enum { SHORT_BRIDGE_MS=650, BRIDGE_MS=1600, PAIR_MS=1750 };
float shuttle_slip_prior(bool travel_left) {
    return travel_left ? row_tune.left_ff*.001f : -.018f;
}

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
    const float decel=650.f, reserve=decel*.34f;
    return sqrtf(reserve*reserve+2.f*decel*fmaxf(0.f,distance))-reserve;
}
float arc_row_open_stop_mm(const ArcRow *row,float speed) {
    /* A positive acceleration still adds speed while the jerk-limited drive
       hands over to braking. Check the same approach envelope as the planner. */
    float accel=fmaxf(0.f,row->right_accel);
    float peak=fmaxf(speed,row->speed)+accel*accel/(2.f*row_tune.jerk);
    return .34f*peak+peak*peak/(2.f*650.f);
}
bool arc_row_open_can_stop(const ArcRow *row,float remaining,float speed) {
    return arc_row_open_stop_mm(row,speed)<=fmaxf(0.f,remaining);
}
static void ramp(float *speed,float *accel,float goal,float up,float down,float jerk,float dt) {
    /* Damped velocity tracking. Carry the acceleration across target changes;
       easing out of a ramp is as important as easing into it. */
    const float omega=14.f;
    float old=*accel;
    float rate=omega*omega*(goal-*speed)-2.f*omega*old;
    *accel=limit(old+limit(rate,-jerk,jerk)*dt,-down,up);
    *speed+=.5f*(old+*accel)*dt;
    if (fabsf(*speed-goal)<.4f && fabsf(*accel)<4.f) {
        *speed=goal; *accel=0.f;
    }
}

void arc_row_begin(ArcRow *row,float initial_right_speed,float forward_at_handoff) {
    *row=(ArcRow){0};
    row->speed=limit(initial_right_speed,0.f,row_tune.cruise);
    row->forward_origin=forward_at_handoff;
    row->entry_forward=forward_at_handoff;
    row->entry_trim=true;
    row->front_goal=75.f;
    row->aisle_middle=65.f;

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

static void update_front_wall(FrontWallEstimate *w,const NavRange *ray,float capture_odom) {
    if (ray->mm<40.f || ray->mm>=250.f) return;
    if (!w->initialized || ray->stamp_ms-w->accepted>350u) {
        *w=(FrontWallEstimate){.distance=ray->mm,.odom=capture_odom,.p00=36.f,.p11=3600.f,
            .stamp=ray->stamp_ms,.accepted=ray->stamp_ms,.initialized=true};
        return;
    }
    if (w->stamp==ray->stamp_ms) return;
    float t=(ray->stamp_ms-w->stamp)*.001f;
    float dx=capture_odom-w->odom;
    w->distance-=dx+w->bias*t;
    w->stamp=ray->stamp_ms;
    w->odom=capture_odom;
    /* State transition [1,-t;0,1]. Allow wheel displacement noise and
       a random walk in unobserved normal slip. Covariance units use mm and s. */
    const float q=2500.f, measurement_var=36.f;
    float p00=w->p00-2.f*t*w->p01+t*t*w->p11+64.f*t+q*t*t*t/3.f;
    float p01=w->p01-t*w->p11-q*t*t*.5f;
    w->p11+=q*t;
    w->p00=p00; w->p01=p01;
    float residual=ray->mm-w->distance, variance=p00+measurement_var;
    if (residual*residual>9.f*variance) return;
    w->distance+=p00/variance*residual;
    w->bias=limit(w->bias+p01/variance*residual,-160.f,160.f);
    w->p11-=p01*p01/variance;
    w->p00=p00*measurement_var/variance;
    w->p01=p01*measurement_var/variance;
    w->accepted=ray->stamp_ms;
}

/* The drive's own motor loops remain active. This body-speed PI closes the
   gap between the planned translation and the four-wheel encoder estimate. */
static float wheel_velocity(RowWheelLoop *loop,float reference,float measured,float dt,float slew) {
    float bound=fminf(.10f*fabsf(reference),45.f);
    float error=reference-measured;
    float prop=.001f*row_tune.speed_p*error;
    if (row_tune.speed_i==0 || fabsf(reference)<12.f) loop->integral=0.f;
    else if ((prop+loop->integral)*copysignf(1.f,error)<bound)
        loop->integral+=.001f*row_tune.speed_i*error*dt;
    loop->integral=limit(loop->integral,-bound,bound);
    float goal=limit(prop+loop->integral,-bound,bound);
    loop->correction+=limit(goal-loop->correction,-slew*dt,slew*dt);
    loop->correction=limit(loop->correction,-bound,bound);
    return reference+loop->correction;
}
static void track_velocity(ArcRow *row,float goal,float lateral,float forward,float dt,
                           float *cmd_along,float *cmd_forward) {
    row->speed_feedback+=(lateral-row->speed_feedback)*dt/(.060f+dt);
    ramp(&row->speed,&row->right_accel,goal,row_tune.accel,row_tune.decel,row_tune.jerk,dt);
    *cmd_along=wheel_velocity(&row->tangent_loop,row->speed,row->speed_feedback,dt,140.f);
    if (goal<row->speed || row->dock_hold) *cmd_along=fminf(*cmd_along,row->speed);
    *cmd_forward=wheel_velocity(&row->normal_loop,row->forward_trim,forward,dt,40.f);
}
static float shuttle_normal(ArcRow *row,float error_mm,float closing,float moving,float feed,
                            bool integrate,float dt) {
    if (integrate)
        row->normal_bias=limit(row->normal_bias+.001f*row_tune.front_i*error_mm*dt,-24.f,24.f);
    return limit((1.15f+.001f*row_tune.line_gain)*error_mm
                 -(.60f+.001f*row_tune.line_damping)*closing+moving*row->normal_bias+feed,-88.f,88.f);
}
void arc_row_open_tick(ArcRow *row,float cruise_limit,float remaining,float line_error,float yaw,float lateral,
                       float forward,float dt,float *cmd_along,float *cmd_forward) {
    float heading_room=limit((10.f-fabsf(yaw))/4.f,0.f,1.f);
    float goal=remaining<=4.f ? 0.f :
        fminf(fminf(cruise_limit,row_tune.cruise*heading_room),fminf(brake_speed(remaining),2.4f*remaining));
    float error=copysignf(fmaxf(fabsf(line_error)-2.f,0.f),line_error);
    float moving=limit(row->speed/row_tune.cruise,0.f,1.f);
    float ground_normal=forward-row->slip*lateral;
    float normal=shuttle_normal(row,error,ground_normal,moving,row->slip*row->speed,
                                moving>.4f && fabsf(line_error)<30.f,dt);
    ramp(&row->forward_trim,&row->trim_accel,normal,row_tune.normal_accel,row_tune.normal_accel,row_tune.normal_jerk,dt);
    track_velocity(row,goal,lateral,forward,dt,cmd_along,cmd_forward);
}
/* Hold one normal encoder coordinate. A close wall can move that line
   into the corridor; a wall receding from the window cannot pull it back. */
static float line_trim(ArcRow *row,const NavRange rays[4],uint32_t now,
                       float forward,float vf,float travel,float yaw_deg,float dt,bool docking) {
    const NavRange *front=&rays[NAV_FRONT], *rear=&rays[NAV_REAR];
    bool have_f=fresh(front,now), have_b=fresh(rear,now);
    bool new_f=have_f && (!row->front.initialized || front->stamp_ms!=row->front.stamp);
    bool new_b=have_b && (!row->rear.initialized || rear->stamp_ms!=row->rear.stamp);
    /* 140 mm from chassis centre to the outermost wheel. Account for the
       corner swept towards a flank while the gyro corrects its heading. */
    float swept=140.f*fabsf(sinf(yaw_deg*.017453293f));
    float f=have_f ? limit(face_now(&row->front,front,now,vf),front->mm-5.f,front->mm+5.f)-swept : 4000.f;
    float b=have_b ? limit(face_now(&row->rear,rear,now,-vf),rear->mm-5.f,rear->mm+5.f)-swept : 4000.f;
    if (new_f) row->front.at_forward=forward-vf*exposure_age(front,now);
    if (new_b) row->rear.at_forward=forward-vf*exposure_age(rear,now);
    if (new_f) update_front_wall(&row->wall,front,row->front.at_forward);
    /* During a brief invalid frame keep the local wall plane. Otherwise an
       ~80 ms blank can reverse a normal correction and remove its speed
       ceiling, only to reapply both at the next exposure. */
    bool carry_f=!have_f && row->front.initialized && row->front.mm<200.f && now-row->front.stamp<=360u;
    bool carry_b=!have_b && row->rear.initialized && row->rear.mm<200.f && now-row->rear.stamp<=360u;
    if (carry_f) f=row->front.mm+row->front.at_forward-forward-swept;
    if (carry_b) b=row->rear.mm+forward-row->rear.at_forward-swept;
    /* A missing close sample still denotes a wall. Credit only 75% of
       measured travel away, with 8 mm additional range/slip allowance.
       Both coordinates refer to the same chassis normal and no timer can
       declare the held wall clear. */
    if (row->flank_hold) {
        if (!have_f && row->front.initialized) {
            float away=row->front.at_forward-forward;
            f=row->front.mm+fminf(away,.75f*away)-swept-8.f;
        }
        if (!have_b && row->rear.initialized) {
            float away=forward-row->rear.at_forward;
            b=row->rear.mm+fminf(away,.75f*away)-swept-8.f;
        }
    }
    if (new_f && front->mm<185.f) {
        unsigned mm=(unsigned)front->mm;
        if (!row->front_hits || mm<row->front_min) row->front_min=mm;
        if (mm>row->front_max) row->front_max=mm;
        ++row->front_hits;
    }
    if (new_b) {
        unsigned mm=(unsigned)rear->mm;
        if (!row->rear_hits || mm<row->rear_min) row->rear_min=mm;
        ++row->rear_hits;
    }
    bool tracked=row->wall.initialized && now-row->wall.accepted<=350u &&
                 (have_f ? front->mm>=40.f && front->mm<250.f : carry_f);
    float track_mm=f+swept, closing=row->front.towards;
    if (tracked) {
        const FrontWallEstimate *w=&row->wall;
        float age=(now-w->stamp+EXPOSE_MS)*.001f;
        track_mm=w->distance-(forward-w->odom)-w->bias*age;
        closing=vf+w->bias;
    }
    float upper=forward+(tracked ? track_mm-swept : f)-62.f, lower=forward-b+65.f;
    if (new_f || new_b) {
        /* Ignore the small uncorrectable conflict in an unusually tight
           aisle. Use its middle instead of alternating between two limits. */
        float line=lower<=upper ? limit(row->forward_origin,lower,upper) : .5f*(lower+upper);
        /* Do not consume unobserved clearance when there is only one wall. */
        if (!have_f && !carry_f) line=fminf(line,row->entry_forward+20.f);
        if (!have_b && !carry_b) line=fmaxf(line,row->entry_forward-20.f);
        float change=limit(line-row->forward_origin,-3.f,3.f);
        row->forward_origin+=change;
        if (new_b && change>.1f) ++row->rear_assists;
    }
    row->forward_rate+=(vf-row->forward_rate)*dt/(.14f+dt);
    row->gap_mm+=(row->forward_origin-forward-row->gap_mm)*dt/(.20f+dt);
    float error=row->gap_mm-.001f*row_tune.line_damping*row->forward_rate;
    float excess=fmaxf(0.f,fabsf(error)-row_tune.deadband);
    float normal=limit(.001f*row_tune.line_gain*excess,0.f,.027f*fmaxf(row->speed,0.f));
    float target=docking ? 0.f : copysignf(normal,error);
    /* In the training aisle the forward optical window follows one actual
       wall. Positive normal velocity brings a distant front wall closer. */
    bool front_wall=(have_f || carry_f) && row->front.mm<250.f;
    float feed=0.f;
    if (row->shuttle) {
        /* Estimate normal slip per mm of transverse travel. On a fixed
           front wall, encoder normal travel + change in range is the
           portion of wheel motion which did not translate the chassis. */
        if (new_f && front->mm>28.f && front->mm<145.f && row->speed>165.f) {
            float normal_at=row->front.at_forward;
            if (row->slip_anchor && travel-row->anchor_travel>=120.f) {
                float span=travel-row->anchor_travel;
                if (span<=330.f && fabsf(front->mm-row->anchor_range)<45.f) {
                    float observed=(normal_at-row->anchor_normal+front->mm-row->anchor_range)/span;
                    row->slip+=.23f*(limit(observed,-.14f,.18f)-row->slip);
                }
                row->slip_anchor=false;
            }
            if (!row->slip_anchor) {
                row->slip_anchor=true; row->anchor_range=front->mm;
                row->anchor_normal=normal_at; row->anchor_travel=travel;
            }
        } else if (!front_wall || row->speed<140.f) row->slip_anchor=false;
        if ((new_f || new_b) && have_f && have_b && front->mm<155.f && rear->mm<155.f) {
            float mid=limit(.5f*(front->mm+rear->mm),58.f,75.f);
            row->aisle_middle+=.15f*(mid-row->aisle_middle);
        }
        /* Keep reserve for the trailing corner on the left traverse.
           Fade back to the actual 75 mm end target before docking. */
        float in_motion=limit(row->speed/160.f,0.f,1.f);
        const NavRange *end=&rays[NAV_RIGHT];
        float middle=fresh(end,now)?limit((end->mm-90.f)/180.f,0.f,1.f):1.f;
        float goal=75.f+(row->aisle_middle-75.f)*in_motion*middle;
        row->front_goal+=limit(goal-row->front_goal,-32.f*dt,32.f*dt);
        /* Preserve the encoder prediction between exposures. The current
           raw frame also anchors it when the normal drift changes sign. */
        float observed=have_f && front->mm>=40.f && front->mm<155.f ?
                       front->mm-row->front.towards*exposure_age(front,now) : track_mm;
        float front_error=.65f*track_mm+.35f*observed-row->front_goal;
        feed=row->slip*limit(row->speed,0.f,row_tune.cruise);
        float error_mm=copysignf(fmaxf(fabsf(front_error)-2.f,0.f),front_error);
        /* Actual flank closure includes sideways roller slip. Both optical
           slopes refer to the same normal, with opposite signs. A ridge edge
           is excluded by face_now's near/near exposure pair. */
        float optical=row->front.towards;
        if (have_b && b<145.f && have_f && f<145.f)
            optical=.5f*(optical-row->rear.towards);
        float feedback=tracked ? .35f*closing+.65f*optical : optical;
        float moving=limit(row->speed/row_tune.cruise,0.f,1.f);
        /* Ground-normal velocity target plus learned wheel slip. The
           derivative spans the actuation delay; differentiating again
           at full gain amplified the alternating front/rear correction. */
        target=front_wall ? shuttle_normal(row,error_mm,feedback,moving,feed,
                                          have_f && moving>.4f && !row->flank_hold && fabsf(front_error)<30.f,dt) : 0.f;
        if (!front_wall && have_f && front->mm>=250.f) target=0.f;
    }
    /* One-sided correction, with no pull toward a distant sensor. This
       acts ahead of the emergency stop when the rear corner approaches. */
    float closing_f=.55f*row->forward_rate+.45f*row->front.towards;
    float closing_b=-.55f*row->forward_rate+.45f*row->rear.towards;
    float next_f=f-limit(.28f*closing_f,0.f,15.f);
    float next_b=b-limit(.28f*closing_b,0.f,15.f);
    /* Velocity bounds for the same normal line. Intersect the two
       one-sided corrections; balance the remaining room when both bind. */
    float lower_v=limit(1.6f*((row->shuttle?54.f:60.f)-next_b),-55.f,55.f);
    float upper_v=limit(1.6f*(next_f-57.f),-55.f,55.f);
    if (row->shuttle && front_wall) {
        /* Clearance bounds are ground velocities; convert to the wheel
           command that compensates the estimated roller slip. A closing
           corner always retains its escape direction. */
        lower_v+=b<42.f ? fmaxf(feed,0.f) : feed;
        upper_v+=f<42.f ? fminf(feed,0.f) : feed;
    }
    target=lower_v<=upper_v ? limit(target,lower_v,upper_v) : .5f*(lower_v+upper_v);
    if (row->shuttle && !front_wall) target=fminf(target,0.f);
    if (have_f && f<20.f && !row->front_hold) {row->front_hold=true; ++row->front_holds;}
    if (have_b && b<18.f && !row->rear_hold) {row->rear_hold=true; ++row->rear_holds;}
    if (row->front_hold && f>32.f) {
        row->front_hold=false;
        row->forward_origin=fminf(row->forward_origin,forward);
    }
    if (row->rear_hold && b>31.f) {
        row->rear_hold=false;
        row->forward_origin=fmaxf(row->forward_origin,forward);
    }
    row->flank_hold=row->front_hold || row->rear_hold;
    if (row->front_hold) target=fminf(target,0.f);
    if (row->rear_hold) target=fmaxf(target,0.f);
    bool urgent=f<41.f || b<42.f;
    /* Entry hands over residual forward velocity, which must decay within
       the front clearance before switching to the gentle cruising gains. */
    bool handing= row->entry_trim && fabsf(row->forward_trim)>16.f;
    row->entry_trim=handing;
    float accel=row->shuttle ? row_tune.normal_accel : handing || urgent ? 210.f : 70.f;
    float jerk=row->shuttle ? row_tune.normal_jerk : handing || urgent ? 1500.f : 440.f;
    ramp(&row->forward_trim,&row->trim_accel,target,accel,accel,jerk,dt);
    int sign=row->forward_trim>5.f ? 1 : row->forward_trim< -5.f ? -1 : 0;
    if (sign) {
        if (row->last_trim_sign && sign!=row->last_trim_sign) ++row->reversals;
        row->last_trim_sign=sign;
    }
    if (row->flank_hold) return 0.f;
    /* Budget tangential speed before the actual contact boundary. A real
       near-contact still takes priority. At the boundary this curve meets
       zero continuously instead of dropping from at least 90 mm/s. */
    float margin=fmaxf(fminf(next_f-20.f,next_b-18.f),.5f*fminf(f-20.f,b-18.f));
    float fraction=limit(margin/36.f,0.f,1.f);
    float cap=row_tune.cruise*fraction*fraction*(3.f-2.f*fraction);
    if (row->shuttle) {
        /* Track CH0 with normal translation. A distance error is not a
           tangential stop condition. Reduce cruise only as actual corner
           clearance is consumed, approaching zero at the contact boundary. */
        float frac=limit(margin/row_tune.flank_band,0.f,1.f);
        float heading_room=limit((10.f-fabsf(yaw_deg))/4.f,0.f,1.f);
        cap=row_tune.cruise*fminf(heading_room,frac*frac*(3.f-2.f*frac));
        if (!front_wall || row->align_front) cap=0.f;
    }
    return cap;
}

/* On the first right traverse the rear window follows the continuous last
   ridge before it opens into the outer headland. Locate a real rim between
   adjacent near/far exposures before counting local wheel travel past it. */
static void observe_ridge_end(ArcRow *row,const NavRange *rear,uint32_t now,float position,float vr) {
    if (!fresh(rear,now) || rear->stamp_ms==row->ridge_stamp) return;
    uint32_t interval=rear->stamp_ms-row->ridge_stamp;
    row->ridge_stamp=rear->stamp_ms;
    float capture=position-vr*exposure_age(rear,now);
    if (rear->mm<=180.f) {
        if (!row->ridge_frames || interval>400u || row->open_frames || capture<row->ridge_last-10.f) {
            row->ridge_start=capture;
            row->ridge_frames=0;
            row->edge_armed=false;
        }
        row->ridge_last=capture;
        if (row->ridge_frames<5u) ++row->ridge_frames;
        row->open_frames=0;
        if (row->ridge_frames>=5u && capture-row->ridge_start>=220.f &&
            capture-row->start_right>=1500.f)
            row->edge_armed=true;
    } else if (row->edge_armed && rear->mm>=300.f) {
        if (!row->open_frames) {
            row->open_first=capture;
            if (interval>240u || capture-row->ridge_last>36.f || capture<row->ridge_last-5.f) {
                row->edge_armed=false;
                return;
            }
        }
        if (row->open_frames<3u) ++row->open_frames;
    }
}

/* Distances here are measured at CH7's window. Wheel velocity corrects the
   capture latency; neither the odometer coordinate nor a mapped row length
   participates in approach, docking, or completion. */
/* A sub-40 mm return is a proximity indication, not a precise wall fix.
   At a verified reversal it must not drive the car back into the departure wall. */
static bool check_end_echo(ArcRow *row,const NavRange *dest,const NavRange *opposite,
                           uint32_t now,float position,float vr) {
    bool live=fresh(dest,now);
    float travel=position-row->start_right;
    bool near_departure=row->departed_dock && fabsf(travel)<120.f && fresh(opposite,now) &&
                        opposite->mm<=150.f;
    bool expected_far=row->right_tracking && now-row->right_fix_ms<=350u &&
                      row->filtered_right_mm-(position-row->fix_position)>180.f;
    if (!row->checking_end) {
        if (!live || dest->mm>=40.f || !(near_departure || expected_far)) return false;
        row->checking_end=true;
        row->suspect_since=now;
        row->suspect_frames=row->clear_frames=0;
        row->check_stamp=dest->stamp_ms-1u;
        row->near_frames=0;
    }
    if (live && dest->stamp_ms!=row->check_stamp) {
        uint32_t gap=dest->stamp_ms-row->check_stamp;
        row->check_stamp=dest->stamp_ms;
        if (dest->mm<40.f) {
            row->clear_frames=0;
            if (row->suspect_frames<3) ++row->suspect_frames;
        } else {
            float surface=dest->mm+position-vr*exposure_age(dest,now);
            if (row->clear_frames && gap<=250u && fabsf(surface-row->clear_surface)<=35.f) {
                row->checking_end=false;
                row->have_right_fix=row->right_tracking=row->dock_hold=false;
                return false;
            }
            row->clear_surface=surface;
            row->clear_frames=1;
        }
    }
    return true;
}

static float right_goal(ArcRow *row,const NavRange *right,uint32_t now,float position,float vr,bool *at_gap) {
    const float cruise=row_tune.cruise;
    const float end_gap=row->shuttle ? 75.f : 68.f;
    const float search=row->rolling_exit ? 220.f : 180.f;
    bool live=fresh(right,now);
    bool weak=right->kind==NAV_NO_RETURN && now-right->stamp_ms<=MAX_AGE_MS;
    *at_gap=false;
    if (live && (!row->right_hits || right->stamp_ms!=row->right_stamp)) {
        uint32_t interval=right->stamp_ms-row->right_stamp;
        float period=.001f*interval;
        /* Both wheel positions refer to the corresponding exposure, including
           when we accelerated between two sparse distance samples. */
        bool adjacent=row->right_hits && interval<=PAIR_MS;
        float capture_position=position-vr*exposure_age(right,now);
        float residual=right->mm-row->last_right+capture_position-row->previous_sample_position;
        bool pair=adjacent && fabsf(residual)<32.f+fminf(90.f,170.f*period*period);
        if (right->mm>460.f) {
            row->far_frames=interval<=MAX_AGE_MS && row->far_frames ? 2u : 1u;
            if (row->far_frames==2u) {
                row->far_floor=fminf(right->mm,(float)row->last_right);
                row->far_position=capture_position;
                row->far_stamp=right->stamp_ms;
            }
        } else { row->far_frames=0; row->far_stamp=0; }
        ++row->right_hits;
        row->last_right=(unsigned)right->mm;
        row->right_stamp=right->stamp_ms;
        row->previous_sample_position=capture_position;
        float predicted=row->filtered_right_mm;
        uint32_t age=right->stamp_ms-row->right_fix_ms;
        if (row->have_right_fix) predicted-=capture_position-row->fix_position;
        float delta=right->mm-predicted;
        bool matches_prediction=age<=(row->rolling_exit ? 2400u : BRIDGE_MS) && fabsf(delta)<55.f;
        if (!row->have_right_fix || pair || matches_prediction) {
            if (row->have_right_fix && age>row->max_fix_gap_ms) row->max_fix_gap_ms=age;
            if (!row->have_right_fix || age>BRIDGE_MS || fabsf(delta)>55.f)
                row->filtered_right_mm=right->mm;
            else
                row->filtered_right_mm=predicted+.65f*delta;
            row->have_right_fix=true;
            row->right_fix_ms=right->stamp_ms;
            row->fix_speed_mm_s=vr;
            row->fix_position=capture_position;
            if (pair) row->right_tracking=true;
            row->searching=false;
        }
        bool accepted=row->right_fix_ms==right->stamp_ms && row->have_right_fix;
        bool near=accepted && (row->shuttle ? fabsf(right->mm-end_gap)<=5.f :
                               right->mm>=WALL_MIN && right->mm<=end_gap+3.f);
        if (!pair || interval>400u) row->near_frames=row->outside_frames=0;
        if (near) {
            if (row->near_frames<3u) ++row->near_frames;
            row->outside_frames=0;
        } else {
            row->near_frames=0;
            if (accepted && row->outside_frames<2u) ++row->outside_frames;
        }
        if (row->outside_frames>=2u) row->dock_hold=false;
    } else if (row->right_hits && now-row->right_stamp>400u) {
        row->near_frames=row->outside_frames=0;
    }

    uint32_t age=now-row->right_fix_ms;
    if (weak) row->last_weak_ms=right->stamp_ms;
    bool search_echo=weak || (row->last_weak_ms!=0 && now-row->last_weak_ms<300u &&
                             right->stamp_ms!=0 && now-right->stamp_ms<=MAX_AGE_MS);
    /* Use only the last optical fix and short-horizon closure. Never use
       cumulative row travel as a destination. Credit no reverse motion
       while the rangefinder is missing. */
    float closure=position-row->fix_position;
    if (age>MAX_AGE_MS && row->have_right_fix && !row->rolling_exit) {
        float positive_speed=fmaxf(0.f,fmaxf(row->speed,vr));
        float conservative=.5f*(positive_speed+fmaxf(0.f,row->fix_speed_mm_s));
        float elapsed=(fminf((float)age,BRIDGE_MS)+EXPOSE_MS)*.001f;
        closure=fmaxf(closure,conservative*elapsed);
        if (age>BRIDGE_MS) {
            float budget=(cruise+60.f)*((BRIDGE_MS+EXPOSE_MS)*.001f)+search*((age-BRIDGE_MS)*.001f);
            closure=fmaxf(closure,budget);
        }
    }
    if (age>MAX_AGE_MS && row->have_right_fix && row->rolling_exit) {
        /* Wheel odometry remains live. Charge additional uncertainty for
           distance actually travelled since the optical fix, instead of a
           sudden fixed (cruise * 1.65 s) deduction at the 1600 ms boundary. */
        closure=fmaxf(0.f,closure);
        float weight=limit((age-MAX_AGE_MS)/350.f,0.f,1.f);
        closure+=weight*(5.f+.18f*closure);
    }
    float gap=row->filtered_right_mm-end_gap-closure;
    /* Fresh far returns can run along a side panel for several exposures.
       A pair with little apparent closure is still a current free-distance
       observation. Do not keep spending a stale odometric budget to zero
       in the presence of repeated long readings. Never override a recent
       near fix, a single long echo or the close-range braking envelope. */
    bool far_view=row->shuttle && row->far_stamp && now-row->far_stamp<=650u &&
                  row->filtered_right_mm>460.f;
    if (far_view) {
        float spent=fmaxf(0.f,position-row->far_position);
        gap=fmaxf(gap,row->far_floor-end_gap-1.15f*spent-45.f);
    }
    bool close_seen=row->have_right_fix && (row->filtered_right_mm<460.f || gap<180.f);
    bool active_stream=right->stamp_ms!=0 && now-right->stamp_ms<=320u;
    /* A 1-second break in good returns occurred on the competition floor.
       A known distant wall leaves more blind braking room than a near fix.
       Set the horizon from the original fix; the continuously shrinking
       gap below independently limits speed on every control tick. */
    float open_fraction=limit((row->filtered_right_mm-end_gap-120.f)/520.f,0.f,1.f);
    uint32_t bridge_end=SHORT_BRIDGE_MS+(uint32_t)((BRIDGE_MS-SHORT_BRIDGE_MS)*open_fraction);
    if (!active_stream && bridge_end>1150u) bridge_end=1150u;
    bool recent=row->have_right_fix && (age<=bridge_end || row->rolling_exit);
    bool can_search=search_echo && !close_seen && !row->dock_hold;
    bool bridge=recent && age>MAX_AGE_MS && !row->dock_hold;
    if (bridge && !row->bridging) ++row->bridge_episodes;
    row->bridging=bridge;
    bool waiting=false;
    float goal=0.f;
    if (recent) {
        goal=fminf(cruise,fminf(brake_speed(gap),2.4f*fmaxf(gap,0.f)));
        if (!row->right_tracking) goal=fminf(goal,search);
        if (bridge && row->rolling_exit && !far_view) {
            /* A distant verified wall permits continuous movement through
               intermittent samples. Ease from cruise to search; the wall
               budget above independently decreases all the way to zero. */
            float mix=limit(((float)age-650.f)/1300.f,0.f,1.f);
            mix=mix*mix*(3.f-2.f*mix);
            goal=fminf(goal,cruise+(search-cruise)*mix);
            if (gap<=0.f) { waiting=true; goal=0.f; }
        } else if (bridge && !far_view) {
            uint32_t fade_from=bridge_end-400u;
            float mix=age>fade_from ? (age-fade_from)/(float)(bridge_end-fade_from) : 0.f;
            float end_speed=can_search ? search : 0.f;
            mix=mix*mix*(3.f-2.f*mix);
            goal=fminf(goal,cruise+(end_speed-cruise)*mix);
            /* Missing observations cannot command renewed acceleration. */
            goal=fminf(goal,fmaxf(row->speed,0.f));
        }
        /* A backwards trim requires a current echo on the near side; a
           prediction on its own only removes the forward command. */
        if (live && right->stamp_ms==row->right_fix_ms && right->mm<WALL_MIN)
            goal=limit(2.4f*fminf(gap,right->mm-end_gap),-25.f,0.f);
        if (!row->rolling_exit && live && row->near_frames>=3u && fabsf(gap)<=7.f && fabsf(vr)<20.f)
            row->dock_hold=true;
        row->reason=waiting ? "CH7 END BUDGET" : bridge ? "CH7 GAP" :
                    (goal>=cruise-.5f ? "ROW RIGHT" : "CH7 APPROACH");
    } else if (can_search || (row->rolling_exit && !close_seen)) {
        /* CH7 is producing range frames, but cannot yet see a wall. */
        if (!row->searching) { row->searching=true; row->search_since_ms=now; }
        if (row->rolling_exit || now-row->search_since_ms<20000u) { goal=search; row->reason="CH7 SEARCH"; }
        else { row->reason="CH7 NO ECHO"; waiting=true; }
        row->right_tracking=false;
    } else {
        row->reason="WAIT CH7";
        row->right_tracking=false;
        waiting=row->have_right_fix || row->searching;
    }
    if (waiting && !row->range_waiting) ++row->range_waits;
    row->range_waiting=waiting;
    if (live && right->mm<300.f) {
        /* Brake on a sudden nearby return while the next frame confirms it. */
        float room=right->mm-end_gap-vr*exposure_age(right,now);
        goal=fminf(goal,brake_speed(room));
        if (row->shuttle && right->stamp_ms==row->right_fix_ms && right->mm<end_gap)
            goal=limit(1.8f*(right->mm-end_gap),-22.f,0.f);
    }
    if (row->dock_hold) {
        goal=0.f;
        *at_gap=live && row->near_frames>=3u && right->stamp_ms==row->right_fix_ms;
        row->reason=*at_gap ? "CH7 AT 65" : "CH7 CONFIRM";
    }
    return goal;
}

bool arc_row_tick(ArcRow *row,const NavInput *in,const NavRange rays[4],
                  float right,float forward,float measured_right,float measured_fwd,
                  float dt,float *cmd_right,float *cmd_fwd) {
    uint32_t now=in->now_ms;
    float od_age=in->odom_age_ms*.001f;
    right+=measured_right*od_age;
    forward+=measured_fwd*od_age;
    dt=limit(dt,0,.05f);
    if (!row->initialized) {
        row->initialized=true;
        row->start_right=right;
        row->forward_rate=measured_fwd;
    }

    bool at_gap;
    const NavRange *side=&rays[NAV_RIGHT];
    const NavRange *rear=&rays[NAV_REAR];
    if (row->rolling_exit && !row->shuttle) observe_ridge_end(row,rear,now,right,measured_right);
    bool checking=check_end_echo(row,side,&rays[NAV_LEFT],now,right,measured_right);
    at_gap=false;
    float goal=checking ? 0.f : right_goal(row,side,now,right,measured_right,&at_gap);
    bool ch7_live=fresh(side,now);
    bool lost_ch7=!ch7_live && (!row->have_right_fix || now-row->right_fix_ms>MAX_AGE_MS);
    float edge_travel=right-row->open_first;
    float estimated_right=row->filtered_right_mm-(right-row->fix_position);
    bool known_side=row->have_right_fix &&
                    (now-row->right_fix_ms<=BRIDGE_MS || row->filtered_right_mm<150.f);
    bool edge=row->rolling_exit && row->edge_armed && row->open_frames>=3u &&
              lost_ch7 && fabsf(in->odom_field_yaw_deg)<4.f;
    /* Both edge exposures bracket the endpoint. With the right window
       120 mm outboard, preserve the 65 mm floor in the 400 mm headland
       even if the true edge was at the earlier exposure. */
    float release=0.f;
    if (edge) {
        float bracket=fmaxf(0.f,row->open_first-row->ridge_last);
        float yaw_shift=115.f*fabsf(sinf(in->odom_field_yaw_deg*.017453293f));
        release=fminf(190.f,400.f-120.f-WALL_MIN-bracket-yaw_shift-10.f);
    }
    /* Start moving even if CH7 cannot see across the field. If both
       destination observations are missing, budget only known free travel.
       The diagram is used for clearance on a confirmed entry, never as a
       successful arrival. A near ridge observation renews that budget. */
    if (row->rolling_exit && !row->shuttle && !row->have_right_fix && !edge && !ch7_live) {
        /* The manual right-only test also starts facing across the open
           furrow. A live weak echo there is common before the end wall
           enters range; a completely unobserved manual pose is different. */
        float initial_room=row->mapped_start || row->last_weak_ms ? 2250.f : 135.f;
        float free_until=row->start_right+initial_room;
        if (row->ridge_frames>=2u)
            free_until=fmaxf(free_until,row->ridge_last+185.f);
        goal=fminf(goal,brake_speed(free_until-right));
    }
    if (edge) {
        /* No return on CH7 alone is never a corner. Here CH3 measured the
           end of the ridge. A 400 mm headland provides room for the chassis
           centre ~200 mm past that rim. Brake using this local geometry. */
        goal=fminf(220.f,brake_speed(release+9.f-edge_travel));
        if (known_side) goal=fminf(goal,brake_speed(estimated_right-WALL_MIN));
        row->reason="CH3 END EDGE";
    }
    float max_speed=line_trim(row,rays,now,forward,measured_fwd,right,in->odom_field_yaw_deg,dt,row->dock_hold);
    if (!row->flank_slow && goal>max_speed+18.f && !row->flank_hold) {
        row->flank_slow=true; ++row->flank_slows;
    } else if (goal<=max_speed || row->flank_hold) row->flank_slow=false;
    goal=limit(goal,-max_speed,max_speed);
    if (fresh(side,now) && side->mm<18.f) {
        goal=fminf(goal,0.f);
        if (row->speed>0.f) row->speed=row->right_accel=0.f;
        row->reason="CH7 NEAR CONTACT";
    }
    if (row->flank_hold) {
        row->speed=row->right_accel=0.f;
        row->reason="ROW SIDE CLEARANCE";
    }
    if (checking) {
        goal=row->speed=row->right_accel=0.f;
        row->reason="END ECHO CHECK";
    }
    track_velocity(row,goal,measured_right,measured_fwd,dt,cmd_right,cmd_fwd);
    if (*cmd_fwd<row->min_forward_cmd) row->min_forward_cmd=(int)*cmd_fwd;
    if (*cmd_fwd>row->max_forward_cmd) row->max_forward_cmd=(int)*cmd_fwd;
    if (measured_fwd<row->min_forward_feedback) row->min_forward_feedback=(int)measured_fwd;
    if (measured_fwd>row->max_forward_feedback) row->max_forward_feedback=(int)measured_fwd;
    /* The first long exposure is the outer bound of a <=36mm edge bracket.
       The remaining lateral carry is small. Any recent contradictory
       right wall observation vetoes the edge until it can be resolved. */
    bool side_agrees=!known_side || (estimated_right>=WALL_MIN && estimated_right<=145.f);
    if (edge && !row->flank_hold && side_agrees && !(fresh(rear,now) && rear->mm<300.f) &&
        edge_travel>=release &&
        fabsf(measured_right)<=48.f && fabsf(row->speed)<=48.f) {
        row->edge_exit=true;
        row->reason="CH3 EDGE TO BACK";
        return true;
    }
    if (row->shuttle)
        return row->near_frames>=2u && ch7_live && side->stamp_ms==row->right_fix_ms &&
               fabsf(measured_right)<=18.f && fabsf(row->speed)<=18.f;
    if (row->rolling_exit && !row->flank_hold && row->right_tracking &&
        fresh(side,now) && side->stamp_ms==row->right_fix_ms) {
        bool near_ridge=row->rear.initialized && now-row->rear.stamp<=350u && row->rear.mm<100.f;
        float turn_gap=near_ridge ? 80.f : (fresh(rear,now) ? 105.f : 100.f);
        /* Include the exposure age, command latency, and the time needed to
           shed the live lateral speed. Only the right lidar opens the turn. */
        float vr=fmaxf(0.f,fmaxf(row->speed,measured_right));
        float stopping=vr*(exposure_age(side,now)+.26f)+vr*vr/(2.f*480.f)+fminf(8.f,.15f*vr);
        if (side->mm<=turn_gap && side->mm>=WALL_MIN+stopping) {
            row->reason="CH7 TO BACK";
            return true;
        }
    }
    return at_gap && !row->flank_hold && fabsf(row->speed)<2.f && fabsf(row->forward_trim)<2.f;
}

