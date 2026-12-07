#include "row_patrol.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

void row_patrol_init(RowPatrol *r,int direction,uint32_t now) {
    memset(r,0,sizeof *r);
    r->direction=direction; r->phase=RW_WAIT; r->stop_mm=r->route_mm=ROW_LENGTH_MM; r->since=now;
    r->scout_speed_ceiling=ROW_SCOUT_MM_S; r->recenter_fraction=1.f; r->recenter_near_mm=75.f;
    /* R31.19/20 loaded right runs: encoder normal displacement minus the
       displacement observed between the two ridges was 428/444 mm in 2.2 m. */
    r->slip_ratio=direction<0 ? .20f : 0.f;
}
bool row_patrol_plan(RowPatrol *r,uint32_t id,int stop_mm) {
    if (r->phase!=RW_SCOUT || !r->pose_valid || !id || stop_mm<0 ||
        stop_mm>r->route_mm || stop_mm<r->s-4.f) return false;
    r->phase=RW_APPROACH; r->target_id=id; r->stop_mm=stop_mm;
    r->approach_stop_mm=stop_mm;
    r->fine_since=0; r->fine_count=0;
    r->resting=false; r->station_since=0;
    return true;
}
void row_patrol_resume(RowPatrol *r,uint32_t now) {
    r->target_id=0; r->stop_mm=r->route_mm; r->phase=RW_SCOUT;
    r->fine_since=0; r->fine_count=0;
    r->lean_target_mm=0.f; r->jog_start_s=0.f; r->jog_peak_vel=0.f; r->yaw_recover=false;
    r->since=now; r->resting=false; r->station_since=0; r->observation_ms=0;
    r->approach_observed=false; r->clear_ms=0; r->confirmed_clear=false;
    r->ridge_wait_since=0; r->scout_speed_ceiling=ROW_SCOUT_MM_S;
    r->drift_origin_valid=false; r->drift_prev_obs=0.f;
}
static const float ridge_decel=350.f, response_s=.34f;
static float ridge_brake_speed(float distance) {
    float reserve=ridge_decel*response_s;
    return sqrtf(reserve*reserve+2.f*ridge_decel*fmaxf(0.f,distance))-reserve;
}
static float bridge_limit(float mm_left,float seconds_left) {
    return fminf(ridge_brake_speed(mm_left),ridge_decel*fmaxf(0.f,seconds_left));
}
bool row_patrol_track_ridges(RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                             uint32_t now,float yaw_cos,float x) {
    const NavRange *f=&ranges[NAV_FRONT],*b=&ranges[NAV_REAR];
    uint32_t af=now-f->stamp_ms, ab=now-b->stamp_ms;
    float front=(f->mm+cfg->sensor_offset[NAV_FRONT])*yaw_cos;
    float rear=(b->mm+cfg->sensor_offset[NAV_REAR])*yaw_cos;
    bool front_ok=f->kind==NAV_HIT && f->mm>0 && af<=cfg->range_age_ms;
    bool rear_ok=b->kind==NAV_HIT && b->mm>0 && ab<=cfg->range_age_ms;
    if (front_ok && rear_ok && (af>ab?af-ab:ab-af)<=100u && yaw_cos>.98f &&
        fabsf(front+rear-400.f)<=45.f) {
        uint32_t stamp=af>ab ? f->stamp_ms : b->stamp_ms;
        if (!r->have_line || (int32_t)(stamp-r->pair_ms)>0) {
            float observed=x+(front-rear)*.5f;
            r->line_x=r->have_line ? r->line_x+.4f*(observed-r->line_x) : observed;
            float width=front+rear;
            r->wall_width=r->have_line ? r->wall_width+.4f*(width-r->wall_width) : width;
            r->usable_half_gap=.5f*(fminf(400.f,r->wall_width)-cfg->body_length)-cfg->margin;
            r->have_line=true; r->wall_s=r->s; r->wall_sample=stamp;
            r->pair_s=r->s; r->pair_ms=stamp;
        }
        r->ridge_limit=ROW_CLEAR_CRUISE_MM_S;
        return true;
    }
    if (!r->have_line) return false;
    float corner=.5f*(cfg->body_length*yaw_cos+cfg->body_width*sqrtf(fmaxf(0.f,1.f-yaw_cos*yaw_cos)))+cfg->margin;
    if ((front_ok && front<=corner) || (rear_ok && rear<=corner)) {
        r->ridge_limit=0.f;
        return false;
    }
    /* One fresh face can locate the center using the last measured width.
       Limit the entire single-face interval from the last qualified pair.
       A leaf, an opening or two contradictory faces cannot refresh either bound. */
    float paired=bridge_limit(360.f-fabsf(r->s-r->pair_s),3.2f-(now-r->pair_ms)*.001f);
    if (front_ok!=rear_ok && yaw_cos>.98f && paired>0.f) {
        float observed=x+(front_ok ? front-.5f*r->wall_width : .5f*r->wall_width-rear);
        uint32_t stamp=front_ok ? f->stamp_ms : b->stamp_ms;
        if (fabsf(observed-r->line_x)<=22.5f && stamp!=r->wall_sample) {
            r->line_x+=.2f*(observed-r->line_x);
            r->wall_s=r->s; r->wall_sample=stamp;
        }
    }
    float blind=bridge_limit(180.f-fabsf(r->s-r->wall_s),1.6f-(now-r->wall_sample)*.001f);
    r->ridge_limit=fminf(ROW_SCOUT_MM_S,fminf(paired,blind));
    return r->ridge_limit>0.f;
}
void row_patrol_observe_drift(RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                              uint32_t now,float yaw_cos,float x) {
    const NavRange *f=&ranges[NAV_FRONT], *b=&ranges[NAV_REAR];
    uint32_t af=now-f->stamp_ms, ab=now-b->stamp_ms;
    float front=(f->mm+cfg->sensor_offset[NAV_FRONT])*yaw_cos;
    float rear=(b->mm+cfg->sensor_offset[NAV_REAR])*yaw_cos;
    bool pair=f->kind==NAV_HIT && b->kind==NAV_HIT && f->mm>0.f && b->mm>0.f &&
              af<=cfg->range_age_ms && ab<=cfg->range_age_ms &&
              (af>ab?af-ab:ab-af)<=100u && yaw_cos>.98f &&
              fabsf(front+rear-400.f)<=45.f && r->velocity>=80.f;
    if (!pair) {
        r->drift_origin_valid=false;
        return;
    }
    float mid=x+.5f*(front-rear);
    if (!r->drift_origin_valid) {
        r->drift_origin_x=mid; r->drift_origin_s=r->s; r->drift_origin_valid=true;
        return;
    }
    float ds=r->s-r->drift_origin_s;
    if (ds<0.f || ds>250.f) {
        r->drift_origin_x=mid; r->drift_origin_s=r->s;
        return;
    }
    if (ds>=45.f) {
        float obs=(mid-r->drift_origin_x)/ds;
        if (fabsf(obs)<=.42f) {
            if (fabsf(obs)<.03f) obs=0.f;
            if (obs==0.f && r->drift_prev_obs==0.f) {
                r->drift_slip+=.35f*(0.f-r->drift_slip);
            } else if (fabsf(r->drift_slip)>=.05f ||
                       (obs*r->drift_prev_obs>0.f && fabsf(obs)>=.05f && fabsf(r->drift_prev_obs)>=.05f)) {
                obs=fmaxf(-.38f,fminf(.38f,obs));
                float gain=fmaxf(.25f,fminf(.55f,ds/120.f));
                r->drift_slip+=gain*(obs-r->drift_slip);
                ++r->drift_samples;
            }
            r->drift_prev_obs=obs;
        }
        r->drift_origin_x=mid; r->drift_origin_s=r->s;
    }
}
/* Existing ridge slew limits. Reserve .34 s for sensing and actuation, as in
   the shuttle braking model, using the ridge controller's own deceleration. */
float row_ridge_stop_mm(float speed) {
    float v=fmaxf(0.f,speed);
    return response_s*v+v*v/(2.f*ridge_decel);
}
bool row_ridge_can_stop(float remaining,float speed) {
    float v=fmaxf(0.f,speed);
    if (v<=3.f && fabsf(remaining)<=4.f) return true;
    return remaining>=row_ridge_stop_mm(v);
}

float row_ridge_scout_ceiling(RowPatrol *r,float requested,float dt) {
    /* Apply a lower limit immediately. Raise it gradually as the view and
       corridor clear, before the normal acceleration and stopping limits. */
    r->scout_speed_ceiling=fminf(requested,r->scout_speed_ceiling+ROW_PATROL_LIMIT_RISE_MM_S2*dt);
    return r->scout_speed_ceiling;
}
static float smooth_fraction(float fraction) {
    float x=fmaxf(0.f,fminf(1.f,fraction));
    return x*x*(3.f-2.f*x);
}
static bool update_ridge_motion(RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                                uint32_t now,float cos_yaw,float x) {
    float face[2];
    uint32_t age[2],elapsed[2];
    for (unsigned i=0;i<2;++i) {
        age[i]=now-ranges[i].stamp_ms;
        face[i]=(ranges[i].mm+cfg->sensor_offset[i])*cos_yaw;
        elapsed[i]=ranges[i].stamp_ms-r->face_stamp[i];
    }
    bool pair=ranges[0].kind==NAV_HIT && ranges[1].kind==NAV_HIT &&
              ranges[0].mm>0.f && ranges[1].mm>0.f && cos_yaw>.98f &&
              age[0]<=cfg->range_age_ms && age[1]<=cfg->range_age_ms &&
              (age[0]>age[1]?age[0]-age[1]:age[1]-age[0])<=100u &&
              fabsf(face[0]+face[1]-400.f)<=45.f;
    if (!pair) {
        r->face_sample_valid=r->optical_rate_valid=r->slip_origin_valid=false;
        return false;
    }
    float mid=x+.5f*(face[0]-face[1]);
    if (!r->slip_origin_valid) {
        r->slip_origin_x=mid; r->slip_origin_s=r->s; r->slip_origin_valid=true;
    }
    if (r->face_sample_valid && (elapsed[0]<100u || elapsed[1]<100u)) return true;
    if (r->face_sample_valid && elapsed[0]<=300u && elapsed[1]<=300u) {
        for (unsigned i=0;i<2;++i)
            r->closing_mm_s[i]=(r->face_distance[i]-face[i])*1000.f/(float)elapsed[i];
        /* Two opposite faces should report equal and opposite velocity on
           parallel ridges. Contradictory slopes cannot replace wheel data. */
        r->optical_rate_valid=fabsf(r->closing_mm_s[0]+r->closing_mm_s[1])<=50.f;
        r->rate_stamp=now-(age[0]>age[1]?age[0]:age[1]);
        float ds=r->s-r->slip_origin_s;
        if (!r->optical_rate_valid || ds>250.f) {
            /* Never bridge bad or contradictory rates with later good data. */
            r->slip_origin_x=mid; r->slip_origin_s=r->s;
        } else if (ds>=35.f) {
            float observed=(mid-r->slip_origin_x)/ds;
            if (fabsf(observed)<=.5f) {
                float gain=fminf(1.f,ds/100.f);
                r->slip_ratio+=gain*(fmaxf(-.30f,fminf(.30f,observed))-r->slip_ratio);
                r->slip_displacement_mm+=observed*ds;
                r->slip_covered_mm+=ds;
                ++r->slip_sample_count;
            }
            r->slip_origin_x=mid; r->slip_origin_s=r->s;
        }
    } else {
        r->optical_rate_valid=false;
        r->slip_origin_x=mid; r->slip_origin_s=r->s;
    }
    for (unsigned i=0;i<2;++i) {
        r->face_distance[i]=face[i]; r->face_stamp[i]=ranges[i].stamp_ms;
    }
    r->face_sample_valid=true;
    return true;
}
static float ridge_gap(const RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                       unsigned i,uint32_t now,float ca,float sa) {
    const NavRange *v=&ranges[i];
    if (v->kind!=NAV_HIT || !(v->mm>0.f) || now-v->stamp_ms>cfg->range_age_ms) return NAN;
    float half=.5f*cfg->body_length+(i==NAV_REAR?r->rear_extension_mm:0.f);
    return (v->mm+cfg->sensor_offset[i]-half)*ca-.5f*cfg->body_width*sa;
}
bool row_ridge_body_clear(const RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                          uint32_t now,float yaw) {
    float angle=fabsf(yaw)*.01745329252f,ca=cosf(angle),sa=sinf(angle);
    for (unsigned i=NAV_FRONT;i<=NAV_REAR;++i) {
        float gap=ridge_gap(r,cfg,ranges,i,now,ca,sa);
        if (gap<=cfg->margin+(i==NAV_REAR?r->rear_reserve_mm:0.f)) return false;
    }
    return true;
}
static float median_gap(const float v[3]) {
    return fmaxf(fminf(v[0],v[1]),fminf(fmaxf(v[0],v[1]),v[2]));
}
bool row_ridge_recenter(RowPatrol *r,const NavConfig *cfg,const NavRange rays[4],
                        uint32_t now,float yaw,float rate,float dt) {
    float a=fabsf(yaw)*.01745329252f,ca=cosf(a),sa=sinf(a);
    float front=ridge_gap(r,cfg,rays,NAV_FRONT,now,ca,sa);
    float rear=ridge_gap(r,cfg,rays,NAV_REAR,now,ca,sa)-r->rear_reserve_mm;
    if (dt==0.f && !row_ridge_body_clear(r,cfg,rays,now,yaw))
        return isfinite(front) && isfinite(rear) && fmaxf(front,rear)>cfg->margin+10.f;
    uint32_t tf=rays[NAV_FRONT].stamp_ms,tr=rays[NAV_REAR].stamp_ms;
    int32_t skew=(int32_t)(tf-tr);
    if (now-r->gap_update_ms>cfg->range_age_ms) {
        r->gap_count=0; r->gap_votes=r->recenter_dir=0;
        r->recenter_target=0.f; r->recenter_fraction=1.f; r->recenter_near_mm=75.f;
    }
    if (isfinite(front) && isfinite(rear) && skew>=-100 && skew<=100 &&
        tf!=r->gap_stamp[0] && tr!=r->gap_stamp[1] && now-r->gap_update_ms>=40u) {
        r->gap_stamp[0]=tf; r->gap_stamp[1]=tr; r->gap_update_ms=now;
        r->gap_history[0][r->gap_index]=front; r->gap_history[1][r->gap_index]=rear;
        r->gap_index=(r->gap_index+1u)%3u;
        if (r->gap_count<3u) ++r->gap_count;
        if (r->gap_count==3u) {
            float instant_error=.5f*(front-rear);
            front=median_gap(r->gap_history[0]); rear=median_gap(r->gap_history[1]);
            float near=fminf(front,rear),error=.5f*(front-rear);
            r->recenter_near_mm=near;
            /* Never halt mid-run on ridge clearance; steer actively to keep moving. */
            r->recenter_blocked=false;
            float swing=.5f*cfg->body_width*.01745329252f*fminf(3.f,.12f*fabsf(rate));
            int side=error>0.f ? 1 : -1;
            if (r->recenter_dir && r->recenter_dir*error<=3.f) r->recenter_dir=0;
            float width=(rays[NAV_FRONT].mm+cfg->sensor_offset[NAV_FRONT]+
                         rays[NAV_REAR].mm+cfg->sensor_offset[NAV_REAR])*ca;
            bool paired_width=fabsf(width-400.f)<=45.f;
            bool active_center=r->jog_recenter || r->center_hold;
            bool close=near-swing<cfg->margin+(r->jog_recenter?35.f:33.f);
            bool real_drift=fabsf(r->drift_slip)>=0.05f;
            float err_thresh=r->jog_recenter ? (real_drift ? 10.f : 16.f) : (real_drift ? 10.f : 28.f);
            bool off_center=active_center && paired_width && fabsf(error)>err_thresh;
            if (!r->recenter_dir && ((close && fabsf(error)>12.f) || off_center)) {
                r->gap_votes=side*r->gap_votes>0 ? r->gap_votes+side : side;
                if (abs(r->gap_votes)>=(r->jog_recenter?2:3)) r->recenter_dir=side;
            } else r->gap_votes=0;
            float active_error=r->recenter_dir*error;
            /* Use the newest credible pair to release a correction as the
               chassis returns to center. Only filtered samples choose a side. */
            if (active_center && paired_width)
                active_error=fminf(active_error,r->recenter_dir*instant_error);
            float strength=smooth_fraction((active_error-4.f)/26.f);
            float max_angle=active_center ? (near<18.f ? 18.f : 14.f) : (near<18.f ? 16.f : 13.f);
            r->recenter_target=r->recenter_dir*max_angle*strength;
            float wall_pressure=smooth_fraction((cfg->margin+25.f-near)/25.f);
            float center_pressure=active_center && paired_width ? 0.25f*smooth_fraction((fabsf(error)-26.f)/24.f) : 0.f;
            r->recenter_fraction=1.f-.4f*strength*fmaxf(wall_pressure,center_pressure);
        }
    } else if (isfinite(front)!=isfinite(rear) && now-r->gap_update_ms>=40u) {
        /* When one face presses into its blind zone, steer toward the open side. */
        float open_gap=isfinite(front) ? front : rear;
        if (open_gap>65.f) {
            r->gap_update_ms=now;
            r->recenter_blocked=false;
            r->recenter_near_mm=10.f;
            r->recenter_dir=isfinite(front) ? 1 : -1;
            r->recenter_target=r->recenter_dir*14.f;
            r->recenter_fraction=0.75f;
        }
    }
    float response=.14f;
    if (r->jog_recenter || r->center_hold) response=fabsf(r->recenter_target)<fabsf(r->recenter_angle) ? .05f : .09f;
    r->recenter_angle+=(r->recenter_target-r->recenter_angle)*dt/(response+dt);
    return true;
}
float row_ridge_clearance(RowPatrol *r,const NavConfig *cfg,const NavRange ranges[4],
                          uint32_t now,float line_error,float yaw,float yaw_rate,
                          float normal_mm_s,float normal_accel,RowNormalCorrection *normal) {
    /* Distances are measured from the vehicle centre along the fixed normal.
       Positive line_error means the front face is farther away. Check both
       raw faces independently so a narrowing cannot be hidden by the filter. */
    float yaw_rad=fabsf(yaw)*.01745329252f;
    float cos_yaw=cosf(yaw_rad);
    float gap[2];
    bool pair=update_ridge_motion(r,cfg,ranges,now,cos_yaw,r->line_x-line_error);
    bool optical=pair && r->optical_rate_valid && now-r->rate_stamp<=cfg->range_age_ms;
    float slip_velocity=r->slip_ratio*fmaxf(0.f,r->velocity);
    for (unsigned face=NAV_FRONT;face<=NAV_REAR;++face) {
        const NavRange *v=&ranges[face];
        float sign=face==NAV_FRONT ? 1.f : -1.f;
        float distance=.5f*r->wall_width+sign*line_error;
        uint32_t age=now-v->stamp_ms;
        if (v->kind==NAV_HIT && v->mm>0.f && age<=cfg->range_age_ms)
            distance=fminf(distance,(v->mm+cfg->sensor_offset[face])*cos_yaw);
        float reaction=cfg->delay_s+.001f*fminf((float)age,(float)cfg->range_age_ms);
        float swing=fminf(1.5707963f,yaw_rad+.01745329252f*fabsf(yaw_rate)*reaction);
        /* Full half-length is a conservative bound on the projected length.
           Include the corner's rotation and movement toward this face before
           normal velocity can reverse under the configured slew limit. */
        float half_extent=.5f*(cfg->body_length+cfg->body_width*sinf(swing));
        if (face==NAV_REAR) half_extent+=r->rear_extension_mm+r->rear_reserve_mm;
        float slip_corrected=sign*(normal_mm_s-slip_velocity);
        float toward=optical ? fmaxf(slip_corrected,r->closing_mm_s[face]+12.f)
                             : fmaxf(sign*normal_mm_s,slip_corrected);
        toward=fmaxf(0.f,toward);
        gap[face]=distance-half_extent-toward*reaction-.5f*toward*toward/normal_accel;
    }
    /* Start steering before the transverse speed is affected. Equal walls
       farther than this band require no normal displacement. */
    float steer=3.f*cfg->margin;
    normal->avoid_mm=fmaxf(0.f,steer-gap[NAV_REAR])-fmaxf(0.f,steer-gap[NAV_FRONT]);
    /* Keep a small centre band even where both flanks are clear. A raw
       close face gets priority over the filtered centre when they disagree. */
    float center_error=line_error+.5f*r->rear_extension_mm*cos_yaw;
    float center=copysignf(fmaxf(0.f,fabsf(center_error)-3.f),center_error);
    normal->center_mm=center*smooth_fraction(fabsf(center)/3.f);
    unsigned bias_face=r->slip_ratio>=0.f ? NAV_FRONT : NAV_REAR;
    r->forward_bias_scale=pair ? smooth_fraction((gap[bias_face]-cfg->margin)/(2.f*cfg->margin)) : 0.f;
    return smooth_fraction((fminf(gap[NAV_FRONT],gap[NAV_REAR])-cfg->margin)/cfg->margin);
}
static float row_speed_limit(float yaw,float speed_limit,float room,float centered) {
    /* Full speed <=2.2 deg; rolling correction through 4.5 deg; cleanly yields to 0 at 5.0 deg. */
    float yaw_scale=smooth_fraction((5.0f-fabsf(yaw))/2.8f);
    room=fminf(room,yaw_scale);
    if (speed_limit>ROW_RIDGE_CRUISE_MM_S) {
        centered=fminf(centered,smooth_fraction((3.8f-fabsf(yaw))/2.2f));
        speed_limit=ROW_RIDGE_CRUISE_MM_S+(speed_limit-ROW_RIDGE_CRUISE_MM_S)*centered;
    }
    return speed_limit*room;
}
static float row_stop_speed(RowPatrol *r,float remaining,float limit,float dt) {
    /* The short stopping profile used by a planned fruit and by jogs is
       unaltered. Fast travel uses the shuttle's 650/750 ramp, and returns
       to the short profile as soon as it decelerates back to 180. */
    bool fast_jog=r->direction!=0 && (r->jog_speed_limit_mm_s==0.f || r->jog_speed_limit_mm_s>260.f);
    float high_accel=r->fast_profile ? 500.f : (fast_jog ? 300.f : 240.f);
    float accel=220.f+(high_accel-220.f)*smooth_fraction((r->command-80.f)/100.f);
    float decel=r->fast_profile ? 750.f : ridge_decel;
    float reserve=decel*response_s;
    float brake=sqrtf(reserve*reserve+2.f*decel*fmaxf(0.f,remaining))-reserve;
    float goal=remaining<=4.f ? 0.f : fminf(limit,fminf(brake,2.4f*remaining));
    /* Slew the actual transverse order even while correcting. There is no
       separate cruise integrator to release at full speed after alignment. */
    r->command+=fmaxf(-decel*dt,fminf(accel*dt,goal-r->command));
    return r->command;
}

float row_heading_speed(RowPatrol *r,float remaining,float yaw,float speed_limit,float dt) {
    float scaled=row_speed_limit(yaw,speed_limit,1.f,1.f);
    if (remaining>80.f && speed_limit>=90.f && fabsf(yaw)<=3.5f) scaled=fmaxf(scaled,fminf(speed_limit,85.f));
    return row_stop_speed(r,remaining,scaled,dt);
}
float row_approach_speed(RowPatrol *r,float remaining,float yaw,float speed_limit,float dt) {
    float scaled=row_speed_limit(yaw,speed_limit,1.f,1.f);
    if (remaining>80.f && speed_limit>=90.f && fabsf(yaw)<=3.5f) scaled=fmaxf(scaled,fminf(speed_limit,85.f));
    float accel=260.f, decel=480.f;
    float speed=fmaxf(r->command,fmaxf(0.f,r->velocity));
    float delay_s=.07f+.15f*smooth_fraction(speed/160.f);
    float reserve=decel*delay_s;
    float brake=sqrtf(reserve*reserve+2.f*decel*fmaxf(0.f,remaining))-reserve;
    float goal=remaining<=2.f ? 0.f : fminf(scaled,fminf(brake,3.6f*remaining));
    r->command+=fmaxf(-decel*dt,fminf(accel*dt,goal-r->command));
    return r->command;
}
float row_ridge_speed(RowPatrol *r,float remaining,float line_error,float yaw,
                      float projected_half_width,float speed_limit,float dt) {
    /* Apply the measured corridor envelope to ridge-guided jogs. */
    float usable=r->wall_width>0.f ? r->usable_half_gap : 36.f;
    if (usable<=10.f) usable=10.01f;
    float edge=fabsf(line_error)+projected_half_width;
    float room=smooth_fraction((usable-edge)/(usable-10.f));
    float centered=smooth_fraction((36.f-edge)/22.f);
    return row_stop_speed(r,remaining,row_speed_limit(yaw,speed_limit,room,centered),dt);
}
static float ridge_jog_cruise(int direction) {
    return direction<0 ? 300.f : 340.f;
}
float row_heading_jog_speed(RowPatrol *r,float remaining,float yaw,float lead_mm_s,float dt) {
    float cruise=r->jog_speed_limit_mm_s>0.f ? r->jog_speed_limit_mm_s : ridge_jog_cruise(r->direction);
    float rise_s=r->direction<0 ? 0.95f : 0.90f;
    r->jog_start_s=fminf(rise_s,r->jog_start_s+dt);
    float breakaway=fminf(45.f,cruise);
    float ramp_limit=breakaway+(cruise-breakaway)*smooth_fraction(r->jog_start_s/rise_s);
    float v=fmaxf(0.f,r->velocity);
    if (v>r->jog_peak_vel) r->jog_peak_vel=v;
    else r->jog_peak_vel=fmaxf(v,r->jog_peak_vel-180.f*dt);
    /* Blend out the launch lead over 120..240 mm. Apply yaw slowdown to cruise/ramp
       without double-multiplying the traction cap down into heavy-load stall zone. */
    float release=smooth_fraction((r->s-120.f)/120.f);
    float traction=r->jog_peak_vel+lead_mm_s+cruise*release;
    float ceiling=fminf(cruise*r->recenter_fraction,r->ridge_limit);
    float available=fminf(ramp_limit,row_ridge_scout_ceiling(r,ceiling,dt));
    float yaw_cruise=row_speed_limit(yaw,available,1.f,1.f);
    if (r->jog_heading_room) yaw_cruise=fmaxf(yaw_cruise,fminf(95.f,available));
    float limit=fminf(yaw_cruise,traction);
    return row_stop_speed(r,remaining,limit,dt);
}
float row_jog_speed(RowPatrol *r,float remaining,float yaw,float edge,float dt) {
    float default_lateral=r->have_line ? ridge_jog_cruise(r->direction) : 450.f;
    float limit=r->direction!=0
        ? (r->jog_speed_limit_mm_s>0.f ? r->jog_speed_limit_mm_s : default_lateral)
        : (r->jog_speed_limit_mm_s>0.f ? fminf((float)ROW_SCOUT_MM_S,r->jog_speed_limit_mm_s) : (float)ROW_SCOUT_MM_S);
    if (r->direction!=0) {
        /* Loaded lateral jog candidate. Advance the S-curve only while valid
           feedback permits a motion command. The normal braking envelope still
           applies on short jogs and at the end of the move. */
        const float rise_s=1.05f;
        r->jog_start_s=fminf(rise_s,r->jog_start_s+dt);
        float breakaway=fminf(72.f,limit);
        limit=breakaway+(limit-breakaway)*smooth_fraction(r->jog_start_s/rise_s);
    }
    if (r->have_line) limit=fminf(limit,r->ridge_limit);
    return row_ridge_speed(r,remaining,edge,yaw,0.f,limit,dt);
}

float row_lateral_2200_speed(RowPatrol *r,float remaining,float yaw,float clearance_factor,bool following,float dt) {
    const float launch_s=r->jog_manual_launch ? ROW_MANUAL_JOG_LAUNCH_MS*.001f : .85f;
    const float rise_s=r->have_line?1.10f:1.00f;
    const float default_cruise=r->have_line ? ridge_jog_cruise(r->direction) : 850.f;
    const float cruise=r->jog_speed_limit_mm_s>0.f ? r->jog_speed_limit_mm_s
                                                   : default_cruise;
    const float launch=fminf(r->jog_manual_launch ? (float)ROW_MANUAL_JOG_LAUNCH_MM_S : 75.f,cruise);
    bool holding=!following && r->jog_follow_hold;
    float limit;
    if (r->jog_start_s<launch_s) {
        r->jog_start_s=fminf(launch_s,r->jog_start_s+dt);
        limit=launch*smooth_fraction(r->jog_start_s/launch_s);
    } else {
        if (!holding)
            r->jog_cruise_rise_s=fmaxf(0.f,fminf(rise_s,r->jog_cruise_rise_s+(following?dt:-.5f*dt)));
        limit=launch+(cruise-launch)*smooth_fraction(r->jog_cruise_rise_s/rise_s);
        if (!following) limit=fminf(limit,fmaxf(launch,r->command));
    }
    /* Run 84157 still measured 230 mm/s with only 18 mm to go. Reserve a
       loaded stop, including response lag, independently of command slew. */
    const float plan_decel=r->have_line?530.f:720.f;
    /* When both the request and measured travel have already settled to
       crawl, little coast remains. Don't spend the high-speed lag allowance
       a second time creeping through the last few millimetres. */
    float speed=fmaxf(r->command,r->velocity);
    float delay_s=.09f+.13f*smooth_fraction(speed/160.f);
    float reserve=plan_decel*delay_s;
    float end_speed=sqrtf(reserve*reserve+2.f*plan_decel*fmaxf(0.f,remaining))-reserve;
    /* A live pair permits the regular four-wheel acceleration. A gap uses
       the tracker's bounded single-face/odometry bridge until reacquired. */
    float accel=r->have_line?600.f:950.f;
    float factor=smooth_fraction((6.f-fabsf(yaw))/4.5f);
    if (r->have_line) {
        if (r->ridge_limit<=ROW_SCOUT_MM_S) limit=fminf(limit,r->ridge_limit);
        /* Run 52910: the four motors had not followed the start order yet.
           The next usable heading frame released 88 mm/s in 100 ms although
           measured motion was 6 mm/s. Limit the untracked speed lead, then
           release acceleration progressively after the last correction. */
        if (clearance_factor<.55f) r->jog_recover_s=.22f;
        else r->jog_recover_s=fmaxf(0.f,r->jog_recover_s-dt);
        /* Run 112141: at zero feedback the 52 mm/s tracking cap held all
           four driven wheels stationary. Allow one bounded 0..100 launch;
           first traction, or expiry in tick_jog, ends this exception. */
        if (!following && !holding && !r->jog_cold_start) {
            limit=fminf(limit,fmaxf(75.f,r->velocity+80.f));
            accel=280.f;
        }
        float recovery=smooth_fraction(1.f-r->jog_recover_s/.22f);
        accel=fminf(accel,180.f+770.f*recovery);
        factor=fminf(clearance_factor,factor);
    }
    /* Run 25123: a 52 mm/s wheel-following cap masked the first part of
       a heading correction applied to the nominal 100 mm/s launch speed.
       Scale the achievable speed first, retaining endpoint braking. */
    float yaw_limited=limit*factor;
    if (r->jog_heading_room) yaw_limited=fmaxf(yaw_limited,fminf(95.f,limit));
    float goal=fminf(end_speed,yaw_limited);
    if (r->jog_yaw_crawl) goal=fminf(goal,40.f);
    if (holding) goal=fminf(goal,r->command);
    float urgency=smooth_fraction((.45f-clearance_factor)/.40f);
    float decel=(end_speed<=goal || r->jog_yaw_crawl) ? 1100.f : (360.f+740.f*urgency);
    r->command+=fmaxf(-decel*dt,fminf(accel*dt,goal-r->command));
    return r->command;
}
