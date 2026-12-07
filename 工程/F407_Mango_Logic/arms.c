#include "arms.h"
#include "pc_pick.h"
#include <float.h>
#include <math.h>
#include <string.h>

static bool in_range(float value,float low,float high)
{
    return isfinite(value) && value>=low && value<=high;
}

static bool geometry_ok(const arm_geometry_t *g)
{
    return isfinite(g->x_max) && isfinite(g->z_max) &&
           in_range(g->tolerance_mm,0.01f,g->x_max/4) &&
           in_range(g->pull_mm,g->tolerance_mm,g->z_max) &&
           in_range(g->x_bin,0,g->x_max) &&
           in_range(g->x_clear,g->x_bin+g->tolerance_mm,g->x_max) &&
           in_range(g->z_bin,0,g->z_max) && in_range(g->z_standby,0,g->z_max) &&
           isfinite(g->home_speed_mm_s) && g->home_speed_mm_s>0;
}

static void marked_command(arm_side_t *s,unsigned axis,arm_op_t op,float value,uint8_t mark)
{
    arm_command_t *c=&s->cmd[axis];
    if(c->serial && c->op==op && c->value==value && c->fruit_mark==mark)return;
    if(++s->next_serial==0)++s->next_serial;
    c->serial=s->next_serial;
    c->op=op;
    c->value=value;
    c->fruit_mark=mark;
    c->top_cw_deg=pick_height_cw_deg(mark);
    switch(op){
    case ARM_OPEN:  c->jaw_direction=ARM_JAW_CCW; break;
    case ARM_CLOSE: c->jaw_direction=ARM_JAW_CW; break;
    default:        c->jaw_direction=ARM_JAW_NO_TURN; break;
    }
}

static void command(arm_side_t *s,unsigned axis,arm_op_t op,float value)
{
    marked_command(s,axis,op,value,0);
}

static void enter(arm_side_t *s,arm_state_t next,uint32_t now)
{
    s->state=next;
    s->entered_ms=now;
    s->grip_observed=false;
    s->fruit_in_jaw=false;
    s->detached_observed=false;
    s->claw_still=false;
    s->pull_still=false;
    s->attached_seen=false;
    s->release_observed=false;
}

static void hold_all(arm_side_t *s)
{
    for(unsigned i=0;i<ARM_AXES;i++)command(s,i,ARM_HOLD,0);
}

static void fault(arm_side_t *s,arm_error_t why,uint32_t now)
{
    if(s->state==ARM_FAULT)return;
    hold_all(s);
    s->error=why;
    s->cleared=false;
    enter(s,ARM_FAULT,now);
}

bool arms_init(arms_t *a,const arms_config_t *c)
{
    if(!a||!c||!c->motion_timeout_ms||!c->observation_timeout_ms||
       !c->feedback_ttl_ms||!c->vision_ttl_ms||!c->still_dwell_ms)return false;
    for(unsigned i=0;i<ARM_SIDES;i++)if(!geometry_ok(&c->side[i]))return false;
    memset(a,0,sizeof *a);
    a->config=*c;
    for(unsigned i=0;i<ARM_SIDES;i++){
        arm_side_t *s=&a->side[i];
        static const uint8_t ids[2][ARM_AXES]={{3,1,5},{4,2,6}};
        unsigned group=c->swap_arm_groups?1-i:i;
        for(unsigned axis=0;axis<ARM_AXES;axis++)s->cmd[axis].can_id=ids[group][axis];
        hold_all(s);
    }
    return true;
}

static bool feedback_ok(const arms_t *a,const arm_fb_t *f,uint32_t now)
{
    for(unsigned i=0;i<ARM_AXES;i++)
        if(!f->axis[i].online || now-f->axis[i].received_ms>a->config.feedback_ttl_ms)
            return false;
    return isfinite(f->axis[ARM_X].position_mm) && isfinite(f->axis[ARM_Z].position_mm);
}

static bool accepted(const arm_side_t *s,const arm_fb_t *f,unsigned axis)
{
    return s->cmd[axis].serial==f->axis[axis].accepted_serial;
}

static bool arrived(const arm_side_t *s,const arm_fb_t *f,unsigned axis,float tolerance)
{
    return accepted(s,f,axis) && f->axis[axis].stopped &&
           fabsf(f->axis[axis].position_mm-s->cmd[axis].value)<=tolerance;
}

static bool jaw_open_and_stopped(const arm_side_t *s,const arm_fb_t *f)
{
    return accepted(s,f,ARM_CLAW) && f->claw_is_open && f->axis[ARM_CLAW].stopped;
}

bool arms_mark_x(arms_t *a,unsigned side,bool verified,bool still,
                 const arm_fb_t *f,uint32_t now)
{
    if(!a||side>=ARM_SIDES||!f||!verified||!still||!feedback_ok(a,f,now))return false;
    arm_side_t *s=&a->side[side];
    if(s->state!=ARM_UNREFERENCED||!f->axis[ARM_X].stopped||!f->axis[ARM_Z].stopped)return false;
    command(s,ARM_X,ARM_SET_ORIGIN,0);
    enter(s,ARM_ZERO_X,now);
    return true;
}

static void z_seek(arm_side_t *s,float speed,float position,uint32_t now)
{
    s->home_progress_z=position;
    s->home_progress_ms=now;
    command(s,ARM_Z,ARM_VELOCITY_MM_S,-speed);
    enter(s,ARM_HOME_SEEK,now);
}

bool arms_home_z(arms_t *a,unsigned side,bool still,const arm_fb_t *f,uint32_t now)
{
    if(!a||side>=ARM_SIDES||!f||!still||!feedback_ok(a,f,now))return false;
    arm_side_t *s=&a->side[side];
    const arm_geometry_t *g=&a->config.side[side];
    if(s->state!=ARM_NEEDS_Z||!arrived(s,f,ARM_X,g->tolerance_mm)||
       !f->axis[ARM_Z].stopped||(f->z_upper&&f->z_lower))return false;
    if(f->z_lower){
        command(s,ARM_Z,ARM_VELOCITY_MM_S,g->home_speed_mm_s);
        enter(s,ARM_HOME_RELEASE,now);
    }else z_seek(s,g->home_speed_mm_s,f->axis[ARM_Z].position_mm,now);
    return true;
}

bool arms_preheight(arms_t *a,unsigned side,float z,uint32_t now)
{
    if(!a||side>=ARM_SIDES)return false;
    arm_side_t *s=&a->side[side];
    if(s->state!=ARM_READY || !s->cleared || !in_range(z,0,a->config.side[side].z_max))
        return false;
    if(s->cmd[ARM_Z].op!=ARM_POSITION_MM||s->cmd[ARM_Z].value!=z){
        command(s,ARM_Z,ARM_POSITION_MM,z);
        s->entered_ms=now;
    }
    return true;
}

static bool reachable(const arm_geometry_t *g,float x,float z)
{
    return in_range(x,0,g->x_max) && in_range(z,g->pull_mm,g->z_max);
}

static void begin_stow(arm_side_t *s,const arm_geometry_t *g,uint32_t now)
{
    command(s,ARM_X,ARM_POSITION_MM,g->x_bin);
    command(s,ARM_Z,ARM_POSITION_MM,g->z_standby);
    enter(s,ARM_STOW,now);
}

static void cancel_recheck(arm_side_t *s,const arm_geometry_t *g,uint32_t now)
{
    /* We only request a recheck while the claw is still inside the chassis. */
    s->skipped_job=s->job;
    s->cleared=true;
    begin_stow(s,g,now);
}

bool arms_start(arms_t *a,unsigned side,uint32_t job,float x,float z,uint32_t now)
{
    if(!a||side>=ARM_SIDES||!job)return false;
    arm_side_t *s=&a->side[side];
    if(s->state!=ARM_READY||!s->cleared||s->job==job||
       !reachable(&a->config.side[side],x,z))return false;
    s->job=job;
    s->target_x=x;
    s->target_z=z;
    s->cleared=false;
    enter(s,ARM_PREALIGN,now);
    return true;
}

static bool apply_event(arms_t *a,unsigned side,uint32_t job,arm_event_t event,
                        float x,float z,uint32_t stamp,uint32_t now,uint8_t mark)
{
    if(!a||side>=ARM_SIDES||!job||now-stamp>a->config.vision_ttl_ms)return false;
    arm_side_t *s=&a->side[side];
    if(s->job!=job||(int32_t)(stamp-s->entered_ms)<0 ||
       now-s->entered_ms>a->config.observation_timeout_ms)return false;
    if(event==ARM_EV_FAILED && ((s->state>=ARM_RECHECK && s->state<=ARM_PULL) ||
                                s->state==ARM_RELEASE_CHECK)){
        if(s->state==ARM_RECHECK)cancel_recheck(s,&a->config.side[side],now);
        else fault(s,ARM_ERR_VISION,now);
        return true;
    }
    if((event==ARM_EV_TARGET || event==ARM_EV_TARGET_AT_BOTTOM) && s->state==ARM_RECHECK && a->base_still &&
       (int32_t)(stamp-a->still_since)>=0 && stamp-a->still_since>=a->config.still_dwell_ms &&
       reachable(&a->config.side[side],x,z)){
        s->return_at_bottom=(event==ARM_EV_TARGET_AT_BOTTOM);
        s->target_x=x;
        s->target_z=z;
        command(s,ARM_X,ARM_POSITION_MM,x);
        marked_command(s,ARM_Z,ARM_POSITION_MM,z,mark);
        enter(s,ARM_APPROACH,now);
        return true;
    }
    if(event==ARM_EV_IN_JAW && s->state==ARM_AT_FRUIT){
        s->fruit_in_jaw=true;
        s->observation_ms=stamp;
        return true;
    }
    if(event==ARM_EV_UNCERTAIN && s->state==ARM_PULL){
        if(s->attached_seen && (int32_t)(stamp-s->attached_latest)<0)return false;
        if(s->detached_observed && (int32_t)(stamp-s->observation_ms)<0)return false;
        s->attached_seen=false;
        s->detached_observed=false;
        return true;
    }
    if(event==ARM_EV_ATTACHED && s->state==ARM_PULL){
        /* Unwind only when a stationary, lowered tool leaves a visibly
         * attached fruit. An observation from while Z was descending is stale. */
        if(!s->pull_still || (int32_t)(stamp-s->pull_still_since)<0 ||
           (s->attached_seen && (int32_t)(stamp-s->attached_latest)<=0) ||
           (s->detached_observed && (int32_t)(stamp-s->observation_ms)<=0))return false;
        if(!s->attached_seen || stamp-s->attached_latest>a->config.vision_ttl_ms)
            s->attached_since=stamp;
        s->attached_latest=stamp;
        s->attached_seen=true;
        s->detached_observed=false;
        return true;
    }
    if(event==ARM_EV_GRIPPED && s->state==ARM_GRIP)s->grip_observed=true;
    else if(event==ARM_EV_DETACHED && s->state==ARM_PULL){
        if(s->attached_seen && (int32_t)(stamp-s->attached_latest)<=0)return false;
        s->detached_observed=true;
        s->attached_seen=false;
    }else if(event==ARM_EV_RELEASED && s->state==ARM_RELEASE_CHECK)s->release_observed=true;
    else return false;
    s->observation_ms=stamp;
    return true;
}

bool arms_approach(arms_t *a,unsigned side,uint32_t job,unsigned mark,bool bottom_only,
                   float x,float z,uint32_t stamp,uint32_t now)
{
    if(mark>2)return false;
    return apply_event(a,side,job,bottom_only?ARM_EV_TARGET_AT_BOTTOM:ARM_EV_TARGET,
                       x,z,stamp,now,(uint8_t)mark);
}

bool arms_event(arms_t *a,unsigned side,uint32_t job,arm_event_t event,
                float x,float z,uint32_t stamp,uint32_t now)
{
    return apply_event(a,side,job,event,x,z,stamp,now,0);
}

/* The two switches define opposite directions. A triggered lower switch
 * must still allow the carriage to rise away from the lower stop. */
static bool blocked_z_position(const arm_side_t *s,const arm_fb_t *f,float tolerance)
{
    if(s->cmd[ARM_Z].op!=ARM_POSITION_MM)return false;
    float delta=s->cmd[ARM_Z].value-f->axis[ARM_Z].position_mm;
    return (f->z_lower && delta < -tolerance) || (f->z_upper && delta > tolerance);
}

static void retract_loaded(arm_side_t *s,const arm_geometry_t *g,uint32_t now)
{
    command(s,ARM_Z,ARM_HOLD,0);
    command(s,ARM_X,ARM_POSITION_MM,g->x_bin);
    enter(s,ARM_RETRACT,now);
}

static void tick_side(arms_t *a,unsigned side,const arm_fb_t *f,uint32_t now)
{
    arm_side_t *s=&a->side[side];
    arm_state_t phase=s->state;
    const arm_geometry_t *g=&a->config.side[side];
    if(phase==ARM_UNREFERENCED||phase==ARM_FAULT)return;
    if(!feedback_ok(a,f,now)){fault(s,ARM_ERR_FEEDBACK,now);return;}
    if(f->z_lower&&f->z_upper){fault(s,ARM_ERR_LIMIT,now);return;}
    /* If a hard limit trips during a normal move, only movement away from it
     * is allowed. Both limit inputs are allowed as real points at rest. */
    if(blocked_z_position(s,f,g->tolerance_mm)){fault(s,ARM_ERR_LIMIT,now);return;}
    if((phase==ARM_STOW&&!s->cleared&&!a->base_still)||
       (phase>=ARM_ZERO_X&&phase<=ARM_ZERO_Z && !a->base_still)||
       (((phase>=ARM_APPROACH&&phase<=ARM_RETRACT)||phase==ARM_FINISH_PULL) && !a->base_still)||
       (phase>=ARM_UNPULL&&phase<=ARM_ABORT_RETRACT && !a->base_still)){
        fault(s,ARM_ERR_BASE_MOVING,now);return;
    }
    bool waiting_vision=phase==ARM_RECHECK||phase==ARM_AT_FRUIT||phase==ARM_GRIP||phase==ARM_PULL||phase==ARM_RELEASE_CHECK;
    uint32_t timeout=waiting_vision?a->config.observation_timeout_ms:a->config.motion_timeout_ms;
    if(phase>=ARM_STOW && (!in_range(f->axis[ARM_X].position_mm,-g->tolerance_mm,g->x_max+g->tolerance_mm) ||
                          !in_range(f->axis[ARM_Z].position_mm,-g->tolerance_mm,g->z_max+g->tolerance_mm))){
        fault(s,ARM_ERR_FEEDBACK,now);return;
    }
    if(phase>=ARM_STOW&&phase<=ARM_RECHECK &&
       f->axis[ARM_X].position_mm>g->x_clear){fault(s,ARM_ERR_FEEDBACK,now);return;}
    if((phase==ARM_TO_BIN||phase==ARM_DROP) &&
       f->axis[ARM_X].position_mm>g->x_clear){fault(s,ARM_ERR_FEEDBACK,now);return;}
    if((phase==ARM_RECHECK||phase==ARM_APPROACH||phase==ARM_AT_FRUIT) &&
       !jaw_open_and_stopped(s,f)){
        fault(s,ARM_ERR_FEEDBACK,now);return;
    }
    bool require_z=phase==ARM_AT_FRUIT||phase==ARM_GRIP||phase==ARM_OPEN_AT_TREE||
                   phase==ARM_RELEASE_CHECK||phase==ARM_ABORT_RETRACT;
    bool require_x=phase==ARM_AT_FRUIT||phase==ARM_GRIP||phase==ARM_PULL||phase==ARM_FINISH_PULL||
                   (phase>=ARM_UNPULL && phase<=ARM_RELEASE_CHECK);
    if((require_z && !arrived(s,f,ARM_Z,g->tolerance_mm)) ||
       (require_x && !arrived(s,f,ARM_X,g->tolerance_mm))){
        fault(s,ARM_ERR_FEEDBACK,now);return;
    }

    if(phase==ARM_HOME_SEEK){
        float position=f->axis[ARM_Z].position_mm;
        if(s->home_progress_z-position>=g->tolerance_mm){
            s->home_progress_z=position;
            s->home_progress_ms=now;
        }
        float full_travel_ms=1000.f*g->z_max/g->home_speed_mm_s;
        if(!f->z_lower && (now-s->home_progress_ms>timeout ||
                             now-s->entered_ms>full_travel_ms+timeout)){
            fault(s,ARM_ERR_TIMEOUT,now);return;
        }
    }else if(phase!=ARM_NEEDS_Z && phase!=ARM_READY && now-s->entered_ms>timeout){
        if(phase==ARM_RECHECK)cancel_recheck(s,g,now);
        else fault(s,ARM_ERR_TIMEOUT,now);
        return;
    }

    /* An uncommanded open jaw marks this load as lost. Finish clearing the arm
     * as usual so the other side and the chassis can continue. */
    if((phase==ARM_RETRACT||phase==ARM_TO_BIN) && f->claw_is_open)
        s->skipped_job=s->job;
    if((phase==ARM_PULL||phase==ARM_FINISH_PULL) &&
       (!accepted(s,f,ARM_CLAW)||f->claw_is_open)){
        fault(s,ARM_ERR_FEEDBACK,now);return;
    }

    switch(phase){
    case ARM_ZERO_X:
        if(arrived(s,f,ARM_X,g->tolerance_mm))enter(s,ARM_NEEDS_Z,now);
        break;
    case ARM_HOME_RELEASE:
        if(accepted(s,f,ARM_Z)&&!f->z_lower)
            z_seek(s,g->home_speed_mm_s,f->axis[ARM_Z].position_mm,now);
        break;
    case ARM_HOME_SEEK:
        if(f->z_lower){command(s,ARM_Z,ARM_HOLD,0);enter(s,ARM_HOME_BRAKE,now);}
        break;
    case ARM_HOME_BRAKE:
        if(!f->z_lower){fault(s,ARM_ERR_LIMIT,now);break;}
        if(accepted(s,f,ARM_Z)&&f->axis[ARM_Z].stopped){
            command(s,ARM_Z,ARM_SET_ORIGIN,0);
            enter(s,ARM_ZERO_Z,now);
        }
        break;
    case ARM_ZERO_Z:
        if(!arrived(s,f,ARM_Z,g->tolerance_mm))break;
        begin_stow(s,g,now);
        /* fall through */
    case ARM_STOW:
        if(!f->claw_is_open && f->axis[ARM_CLAW].stopped)command(s,ARM_CLAW,ARM_OPEN,0);
        if(arrived(s,f,ARM_X,g->tolerance_mm)&&arrived(s,f,ARM_Z,g->tolerance_mm)&&
           jaw_open_and_stopped(s,f)){
            s->cleared=true;enter(s,ARM_READY,now);
        }
        break;
    case ARM_READY:
        if(!arrived(s,f,ARM_Z,g->tolerance_mm) && now-s->entered_ms>timeout)
            fault(s,ARM_ERR_TIMEOUT,now);
        break;
    case ARM_PREALIGN:
        if(arrived(s,f,ARM_Z,g->tolerance_mm)&&a->base_still&&
           now-a->still_since>=a->config.still_dwell_ms)enter(s,ARM_RECHECK,now);
        break;
    case ARM_APPROACH:
        if(arrived(s,f,ARM_X,g->tolerance_mm)&&arrived(s,f,ARM_Z,g->tolerance_mm))
            enter(s,ARM_AT_FRUIT,now);
        break;
    case ARM_AT_FRUIT:
        if(s->fruit_in_jaw && now-s->observation_ms<=a->config.vision_ttl_ms){
            command(s,ARM_CLAW,ARM_CLOSE,0);
            enter(s,ARM_GRIP,now);
        }
        break;
    case ARM_GRIP:
        /* A soft finger can stop short of the no-load closed point. Require
         * actual jaw standstill + command acceptance + independent fruit observation. */
        if(!accepted(s,f,ARM_CLAW)||!f->axis[ARM_CLAW].stopped||f->claw_is_open){
            s->claw_still=false;s->grip_observed=false;break;
        }
        if(!s->claw_still){s->claw_still=true;s->claw_still_since=f->axis[ARM_CLAW].received_ms;}
        if(s->grip_observed && (int32_t)(s->observation_ms-s->claw_still_since)>=0 &&
           now-s->observation_ms<=a->config.vision_ttl_ms){
            command(s,ARM_Z,ARM_POSITION_MM,s->target_z-g->pull_mm);
            enter(s,ARM_PULL,now);
        }
        break;
    case ARM_PULL:
        if(accepted(s,f,ARM_Z)&&s->detached_observed&&
           now-s->observation_ms<=a->config.vision_ttl_ms){
            if(s->return_at_bottom && !arrived(s,f,ARM_Z,g->tolerance_mm))
                enter(s,ARM_FINISH_PULL,now);
            else
                retract_loaded(s,g,now);
        }else if(arrived(s,f,ARM_Z,g->tolerance_mm)){
            if(!s->pull_still){s->pull_still=true;s->pull_still_since=f->axis[ARM_Z].received_ms;}
            if(s->attached_seen && s->attached_latest!=s->attached_since &&
               s->attached_latest-s->attached_since>=a->config.still_dwell_ms &&
               now-s->attached_latest<=a->config.vision_ttl_ms){
                command(s,ARM_Z,ARM_POSITION_MM,s->target_z);
                enter(s,ARM_UNPULL,now);
            }
        }else{
            s->pull_still=false;
            s->attached_seen=false;
        }
        break;
    case ARM_FINISH_PULL:
        if(arrived(s,f,ARM_Z,g->tolerance_mm))retract_loaded(s,g,now);
        break;
    case ARM_RETRACT:
        if(accepted(s,f,ARM_X) && f->axis[ARM_X].position_mm<=g->x_clear &&
           accepted(s,f,ARM_Z) && f->axis[ARM_Z].stopped){
            s->cleared=true;
            command(s,ARM_Z,ARM_POSITION_MM,g->z_bin);
            enter(s,ARM_TO_BIN,now);
        }
        break;
    case ARM_TO_BIN:
        if(arrived(s,f,ARM_X,g->tolerance_mm)&&arrived(s,f,ARM_Z,g->tolerance_mm)){
            command(s,ARM_CLAW,ARM_OPEN,0);enter(s,ARM_DROP,now);
        }
        break;
    case ARM_DROP:
        if(jaw_open_and_stopped(s,f)){
            if(s->skipped_job!=s->job)s->completed_job=s->job;
            begin_stow(s,g,now);
        }
        break;
    case ARM_UNPULL:
        if(arrived(s,f,ARM_Z,g->tolerance_mm)){
            command(s,ARM_CLAW,ARM_OPEN,0);
            enter(s,ARM_OPEN_AT_TREE,now);
        }
        break;
    case ARM_OPEN_AT_TREE:
        if(jaw_open_and_stopped(s,f))
            enter(s,ARM_RELEASE_CHECK,now);
        break;
    case ARM_RELEASE_CHECK:
    case ARM_ABORT_RETRACT:
        if(!jaw_open_and_stopped(s,f)){
            fault(s,ARM_ERR_FEEDBACK,now);break;
        }
        if(phase==ARM_RELEASE_CHECK){
            if(s->release_observed && now-s->observation_ms<=a->config.vision_ttl_ms){
                command(s,ARM_X,ARM_POSITION_MM,g->x_bin);
                enter(s,ARM_ABORT_RETRACT,now);
            }
        }else if(accepted(s,f,ARM_X)&&f->axis[ARM_X].position_mm<=g->x_clear){
            s->skipped_job=s->job;
            s->cleared=true;
            begin_stow(s,g,now);
        }
        break;
    default:break;
    }
    /* Catch a newly issued pull/stow/bin command in THIS control cycle. */
    if(blocked_z_position(s,f,g->tolerance_mm))fault(s,ARM_ERR_LIMIT,now);
}

void arms_step(arms_t *a,uint32_t now,bool still,const arm_fb_t fb[ARM_SIDES])
{
    if(!a||!fb)return;
    if(still&&!a->base_still)a->still_since=now;
    a->base_still=still;
    for(unsigned i=0;i<ARM_SIDES;i++)tick_side(a,i,&fb[i],now);
}

bool arms_clear_to_drive(const arms_t *a)
{
    return a&&a->side[0].cleared&&a->side[1].cleared;
}
bool arms_needs_stop(const arms_t *a){return !arms_clear_to_drive(a);}
void arms_abort(arms_t *a,uint32_t now)
{
    if(a)for(unsigned i=0;i<ARM_SIDES;i++)fault(&a->side[i],ARM_ERR_ABORT,now);
}
bool arms_recover(arms_t *a,unsigned side,bool verified,bool still,uint32_t now)
{
    if(!a||side>=ARM_SIDES||!verified||!still)return false;
    arm_side_t *s=&a->side[side];
    if(s->state!=ARM_FAULT)return false;
    s->error=ARM_ERR_NONE;
    s->cleared=false;
    enter(s,ARM_UNREFERENCED,now);
    return true;
}

static bool screw_ok(const arm_screw_t *d)
{
    return d && isfinite(d->lead_mm) && d->lead_mm>0 &&
           isfinite(d->motor_turns_per_screw_turn) && d->motor_turns_per_screw_turn>0 &&
           d->command_steps_per_motor_turn && d->encoder_counts_per_motor_turn &&
           (d->direction==1 || d->direction==-1);
}

bool arms_mm_to_steps(const arm_screw_t *d,float mm,int32_t *steps)
{
    if(!screw_ok(d)||!steps||!isfinite(mm))return false;
    double turns=(double)mm*d->motor_turns_per_screw_turn/d->lead_mm;
    double count=turns*d->command_steps_per_motor_turn*d->direction;
    if(count < INT32_MIN || count > INT32_MAX)return false;
    *steps=(int32_t)(count<0 ? count-0.5 : count+0.5);
    return true;
}

bool arms_counts_to_mm(const arm_screw_t *d,int64_t counts_from_home,float *mm)
{
    if(!screw_ok(d)||!mm)return false;
    double turns=(double)counts_from_home/d->encoder_counts_per_motor_turn;
    double displacement=turns*d->direction*d->lead_mm/d->motor_turns_per_screw_turn;
    if(displacement < -FLT_MAX || displacement > FLT_MAX)return false;
    *mm=(float)displacement;
    return true;
}

bool arms_mm_s_to_rpm(const arm_screw_t *d,float mm_s,float *rpm)
{
    if(!screw_ok(d)||!rpm||!isfinite(mm_s))return false;
    double rate=60.0*mm_s*d->direction*d->motor_turns_per_screw_turn/d->lead_mm;
    if(rate < -FLT_MAX || rate > FLT_MAX)return false;
    *rpm=(float)rate;
    return true;
}
