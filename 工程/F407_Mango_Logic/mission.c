#include "mission.h"
#include <limits.h>
#include <math.h>
#include <string.h>
#define RAD (0.01745329252f)

static float upper(float a,float b){return a>b?a:b;}
static float lower(float a,float b){return a<b?a:b;}
static float sign_y(unsigned side){return side==ARM_LEFT?1.f:-1.f;}
static uint32_t next_id(uint32_t *n){if(++*n==0)++*n;return *n;}
static bool inside(float v,float low,float high){return isfinite(v)&&v>=low&&v<=high;}
static int16_t mm(float v){return (int16_t)(v<0?v-.5f:v+.5f);}
static float yaw_diff(float a,float b){return (float)fmod(fmod(a-b+180.,360.)+360.,360.)-180.f;}

bool mission_init(Mission *m,const MissionConfig *c){
    if(!m||!c||!nav_config_ok(&c->nav)||!inside(c->approach_mm,20,3000)||
       !inside(c->jaw_x_tol_mm,1,100)||!inside(c->reidentify_mm,1,150)||
       !inside(c->ridge_top_mm,1,250)||!inside(c->tool_below_mm,1,200)||
       !inside(c->tool_side_mm,1,200)||!inside(c->tool_foreaft_mm,1,200)||
       c->poll_ms==0||c->reply_ms<=c->poll_ms||c->reply_ms>c->arms.vision_ttl_ms)return false;
    for(int s=0;s<2;s++)for(int i=0;i<3;i++)if(!inside(c->origin[s][i],-2000,2000))return false;
    memset(m,0,sizeof *m);
    m->cfg=*c;
    return arms_init(&m->arms,&c->arms);
}
bool mission_start(Mission *m,float yaw,uint32_t now){
    if(!m||m->armed_start||!nav_start(&m->nav,&m->cfg.nav,yaw))return false;
    m->armed_start=true;m->start_ms=now;
    return true;
}
static FieldFruit to_field(const int16_t point[3],float x,float y,float yaw){
    float c=cosf(yaw*RAD),s=sinf(yaw*RAD);
    FieldFruit f;
    f.x=x+c*point[0]-s*point[1];
    f.y=y+s*point[0]+c*point[1];
    f.z=point[2];
    return f;
}
bool mission_start_stationary(Mission *m,float x,float y,float yaw,uint32_t now){
    if(!m||m->armed_start||!inside(x,0,m->cfg.nav.field_x)||
       !inside(y,0,m->cfg.nav.field_y)||!isfinite(yaw))return false;
    m->drive.x_mm=x;m->drive.y_mm=y;m->yaw=yaw;
    m->start_ms=now;m->stationary=true;m->armed_start=true;
    return true;
}
static void to_body(const Mission *m,FieldFruit f,float body[3]){
    float c=cosf(m->yaw*RAD),s=sinf(m->yaw*RAD);
    float x=f.x-m->drive.x_mm,y=f.y-m->drive.y_mm;
    body[0]=c*x+s*y;body[1]=-s*x+c*y;body[2]=f.z;
}
static bool travel_ok(const Mission *m,unsigned side,const float b[3],float *x,float *z){
    const float *o=m->cfg.origin[side];
    const arm_geometry_t *g=&m->cfg.arms.side[side];
    *x=sign_y(side)*(b[1]-o[1]);*z=b[2]-o[2];
    return inside(*x,0,g->x_max)&&inside(*z,g->pull_mm,g->z_max);
}
static bool near_fruit(FieldFruit a,FieldFruit b,float r){
    float dx=a.x-b.x,dy=a.y-b.y,dz=a.z-b.z;
    return dx*dx+dy*dy+dz*dz<=r*r;
}
static bool clear_field(const Mission *m,unsigned s,FieldFruit f){
    const MissionConfig *c=&m->cfg;
    float edge=c->nav.margin+upper(c->tool_side_mm,c->tool_foreaft_mm);
    return f.x>edge&&f.x<c->nav.field_x-edge&&f.y>edge&&f.y<c->nav.field_y-edge&&
           f.z-c->arms.side[s].pull_mm-c->tool_below_mm>c->ridge_top_mm+c->nav.margin;
}
static void remember(Mission *m,FieldFruit f){
    unsigned i=m->tried_next;
    m->tried[i].fruit=f;m->tried[i].lane=m->nav.lane;
    if(m->tried_count<24)m->tried_count++;
    m->tried_next=(i+1)%24;
}
/* Legal car-centre Y interval, relative to the measured centreline, keeping
   the desired grip centre within single-stage X travel. Leave a tolerance at each end. */
static bool lateral_window(const Mission *m,unsigned s,FieldFruit f,float *low,float *high){
    const arm_geometry_t *g=&m->cfg.arms.side[s];
    float centre=m->cfg.nav.lane_width/2+m->nav.lane*m->cfg.nav.lane_pitch;
    float nominal=f.y-centre-m->cfg.origin[s][1],dy=sign_y(s);
    float spare=NAV_WAYPOINT_TOL_MM+g->tolerance_mm;
    float a=nominal-dy*(g->x_max-spare),b=nominal-dy*spare;
    float limit=nav_pick_offset_limit(&m->cfg.nav);
    *low=upper(-limit,lower(a,b));*high=lower(limit,upper(a,b));
    return *low<=*high;
}
static bool accept_scout(Mission *m,unsigned side,FieldFruit f){
    if(m->group_started||m->pick[side].selected||m->nav.phase!=NAV_ROW||
       m->arms.side[side].state!=ARM_READY)return false;
    float z=f.z-m->cfg.origin[side][2],low,high;
    const arm_geometry_t *g=&m->cfg.arms.side[side];
    if(!inside(z,g->pull_mm,g->z_max)||!clear_field(m,side,f)||
       !lateral_window(m,side,f,&low,&high))return false;
    for(unsigned i=0;i<m->tried_count;i++)
        if(m->tried[i].lane==m->nav.lane&&near_fruit(f,m->tried[i].fruit,m->cfg.reidentify_mm))return false;
    /* Target is stationary in field coordinates. Car stops with the jaw plane on it. */
    float stop_x=f.x-m->cfg.origin[side][0];
    float advance=m->nav.dir*(stop_x-m->drive.x_mm);
    /* A queued fruit can sit just behind the shared stop after its partner clears. */
    float behind=m->cfg.jaw_x_tol_mm;
    if(m->queued&&!m->nav.picking)behind+=upper(0,behind-5.f);
    if(!inside(advance,-behind,m->cfg.approach_mm))return false;
    bool replace=false;
    if(m->nav.picking){
        /* Equal longitudinal grasp tolerances: the midpoint is the centre of
           their intersection. Reserve nav's 5 mm settled-waypoint error per jaw. */
        float shared_half_width=m->cfg.jaw_x_tol_mm-NAV_WAYPOINT_TOL_MM;
        if(fabsf(stop_x-m->nav.pick_x)>2.f*shared_half_width){
            /* Other side saw a farther fruit first. Service the nearer stop, then
               reacquire the farther fruit as driving resumes. */
            if((stop_x-m->nav.pick_x)*m->nav.dir>=0)return false;
            replace=true;
        }else{
            float a,b;
            if(!lateral_window(m,1-side,m->pick[1-side].fruit,&a,&b))return false;
            low=upper(low,a);high=lower(high,b);
            if(low>high){
                /* Both are in the same longitudinal station but require opposite
                   lateral offsets. Recheck the second fruit at its own stop. */
                m->queued_fruit=f;m->queued_side=side;m->queued=true;
                return false;
            }
            stop_x=(stop_x+m->nav.pick_x)/2;
        }
    }
    float offset=lower(high,upper(low,0));
    if(!nav_pick_pose(&m->nav,&m->cfg.nav,stop_x,offset))return false;
    if(replace){m->pick[1-side].selected=false;m->queued=false;}
    m->pick[side].selected=true;
    m->pick[side].pc_mark=0;
    m->pick[side].fruit=f;
    m->pick[side].job=next_id(&m->next_job);
    return true;
}
uint8_t mission_submit_pc_pick(void *controller,const VisionPacket *p,uint32_t now){
    Mission *m=controller;
    if(!m||!p||p->side>1)return V_PICK_INVALID;
    unsigned s=m->cfg.arms.swap_arm_groups?1u-p->side:p->side;
    if(!m->running||m->expired||!m->pose_valid||(!m->stationary&&m->nav.phase!=NAV_ROW)||
       now-m->last_tick_ms>m->cfg.arms.feedback_ttl_ms||
       !m->arms.base_still||now-m->arms.still_since<m->cfg.arms.still_dwell_ms||
       m->arms.side[s].state!=ARM_READY)return V_PICK_NOT_READY;
    if(m->nav.picking||m->group_started||m->queued||m->pick[0].selected||m->pick[1].selected)
        return V_PICK_BUSY;
    for(unsigned i=0;i<4;i++)if(fabsf(m->drive.rpm[i])>.01f)return V_PICK_NOT_READY;
    float ext=p->claw[1]*.1f;
    int16_t centre[3];memcpy(centre,p->xyz,sizeof centre);
    float height=p->claw[2];
    if(p->status==V_MARK_LENGTH){
        if(p->claw[0]!=1 && p->claw[0]!=2)return V_PICK_INVALID;
        const float *marks=m->cfg.pc_mark_z_mm[s];
        if(!inside(marks[1],1,2000)||!inside(marks[0],marks[1]+1,2000))return V_PICK_NOT_READY;
        height=marks[p->claw[0]-1];
        centre[0]=mm(m->cfg.origin[s][0]);centre[1]=mm(m->cfg.origin[s][1]+sign_y(s)*ext);
        centre[2]=mm(height);
    }
    float b[3],x,z;
    for(unsigned i=0;i<3;i++)b[i]=centre[i];
    FieldFruit f=to_field(centre,m->drive.x_mm,m->drive.y_mm,m->yaw);
    float taught=height-m->cfg.origin[s][2];
    const arm_geometry_t *g=&m->cfg.arms.side[s];
    if(!travel_ok(m,s,b,&x,&z)||!clear_field(m,s,f)||
       fabsf(x-ext)>1.f||fabsf(b[0]-m->cfg.origin[s][0])>m->cfg.jaw_x_tol_mm||
       !inside(ext,0,g->x_max)||!inside(taught,g->pull_mm,g->z_max))return V_PICK_INVALID;
    uint32_t job=next_id(&m->next_job);
    if(!arms_start(&m->arms,s,job,ext,taught,now))return V_PICK_NOT_READY;
    m->pick[s].selected=true;m->pick[s].fruit=f;m->pick[s].job=job;
    m->pick[s].pc_mark=(uint8_t)p->claw[0];m->pick[s].pc_extension_dmm=p->claw[1];
    m->query[s].active=false;m->group_started=true;
    remember(m,f);
    return V_PICK_STARTED;
}
static void launch_group(Mission *m,uint32_t now){
    bool chosen[2];
    bool started=false;
    for(unsigned s=0;s<2;s++){
        chosen[s]=m->pick[s].selected;
        if(!chosen[s])continue;
        float b[3],x,z;
        to_body(m,m->pick[s].fruit,b);
        if(travel_ok(m,s,b,&x,&z)&&fabsf(b[0]-m->cfg.origin[s][0])<=m->cfg.jaw_x_tol_mm&&
           arms_start(&m->arms,s,m->pick[s].job,x,z,now))started=true;
        else m->pick[s].selected=false;
        m->query[s].active=false;
    }
    for(unsigned s=0;s<2;s++)if(chosen[s]){
        if(started&&!m->pick[s].selected){
            m->queued_fruit=m->pick[s].fruit;m->queued_side=s;m->queued=true;
        }else remember(m,m->pick[s].fruit);
    }
    m->group_started=started;
    if(!started){m->queued=false;nav_pick_done(&m->nav);}
}
void mission_tick(Mission *m,const NavInput *in,const arm_fb_t fb[2]){
    if(!m||!in||!fb||!m->armed_start)return;
    uint32_t now=in->now_ms;
    m->last_tick_ms=now;
    if(!m->stationary && now-m->start_ms>=300000u && m->nav.phase!=NAV_DONE){
        if(!m->expired){arms_abort(&m->arms,now);m->expired=true;}
        memset(&m->drive,0,sizeof m->drive);return;
    }
    bool still=nav_is_stopped(in);
    arms_step(&m->arms,now,still,fb);
    for(unsigned s=0;s<2;s++){
        if(m->arms.side[s].state==ARM_NEEDS_Z)
            arms_home_z(&m->arms,s,still,&fb[s],now);
        uint32_t completed=m->arms.side[s].completed_job;
        if(completed&&completed!=m->counted[s]){
            m->unload_cycles[s]++;m->counted[s]=completed;
        }
    }
    bool clear=arms_clear_to_drive(&m->arms);
    if(clear)m->running=true;
    bool resume_group=m->group_started&&clear;
    if(resume_group){
        m->group_started=false;
        memset(m->pick,0,sizeof m->pick);
        nav_pick_done(&m->nav);
    }
    if(m->stationary){
        m->pose_valid=still;
        if(!still && m->running && !m->expired){
            arms_abort(&m->arms,now);m->expired=true;
        }
        return;
    }
    m->pose_valid=in->odom_ok&&in->yaw_ok&&isfinite(in->yaw_deg)&&isfinite(in->x_mm)&&isfinite(in->y_mm);
    m->yaw=m->pose_valid?yaw_diff(in->yaw_deg,m->nav.target_yaw):0;
    if(resume_group&&m->queued){
        if(m->pose_valid)accept_scout(m,m->queued_side,m->queued_fruit);
        m->queued=false;
    }
    nav_step(&m->nav,&m->cfg.nav,in,false,clear&&m->running,&m->drive);
    if(m->pose_valid&&m->drive.pick_ready&&!m->group_started&&m->nav.picking)launch_group(m,now);
}
static uint8_t wanted(const Mission *m,unsigned s){
    switch(m->arms.side[s].state){
    case ARM_RECHECK:return V_APPROACH;
    case ARM_AT_FRUIT:return V_AT_FRUIT;
    case ARM_GRIP:return V_GRIP;
    case ARM_PULL:return V_DETACH;
    case ARM_RELEASE_CHECK:return V_RELEASE;
    case ARM_READY:
        if(m->stationary)break;
        if((s==ARM_RIGHT&&m->nav.lane==0)||(s==ARM_LEFT&&m->nav.lane==NAV_LANES-1))break;
        if(m->nav.phase==NAV_ROW&&!m->pick[s].selected&&!m->group_started)return V_SCOUT;
        break;
    default:break;
    }
    return 0;
}
bool mission_request(Mission *m,unsigned s,const arm_fb_t *fb,uint32_t now,VisionPacket *p){
    if(!m||s>1||!fb||!p||!m->running||m->expired||!m->pose_valid)return false;
    uint8_t op=wanted(m,s);
    if(!op)return false;
    VisionQuery *q=&m->query[s];
    if(q->active&&q->request.op==op&&now-q->sent<=m->cfg.reply_ms)return false;
    if(now-m->last_poll[s]<m->cfg.poll_ms)return false;
    for(int i=0;i<2;i++)if(!fb->axis[i].online||now-fb->axis[i].received_ms>m->cfg.arms.feedback_ttl_ms||
                                  !inside(fb->axis[i].position_mm,-1000,2000))return false;
    memset(p,0,sizeof *p);p->op=op;p->side=(uint8_t)s;p->seq=next_id(&m->seq);
    const float *o=m->cfg.origin[s];
    if(op==V_SCOUT){
        p->xyz[0]=(int16_t)m->nav.dir;p->xyz[1]=mm(o[0]);p->xyz[2]=mm(m->cfg.approach_mm);
    }else{
        float b[3];
        p->job=m->pick[s].job;to_body(m,m->pick[s].fruit,b);
        for(int i=0;i<3;i++)p->xyz[i]=mm(b[i]);
    }
    p->claw[0]=mm(o[0]);p->claw[1]=mm(o[1]+sign_y(s)*fb->axis[ARM_X].position_mm);
    p->claw[2]=mm(o[2]+fb->axis[ARM_Z].position_mm);
    q->active=true;q->sent=now;q->request=*p;
    q->field_x=m->drive.x_mm;q->field_y=m->drive.y_mm;
    q->yaw=m->yaw;q->lane=m->nav.lane;
    m->last_poll[s]=now;
    return true;
}
bool mission_reply(Mission *m,const VisionPacket *p,uint32_t now){
    if(!m||!p||p->side>1||p->status==V_REQUEST||m->expired||!m->pose_valid)return false;
    unsigned s=p->side;
    VisionQuery *q=&m->query[s];
    uint32_t elapsed=now-q->sent;
    if(!q->active||q->request.op!=p->op||q->request.seq!=p->seq||q->request.job!=p->job||
       elapsed>m->cfg.reply_ms||p->age_ms>elapsed||p->op!=wanted(m,s)||q->lane!=m->nav.lane)return false;
    q->active=false;
    if(p->status==V_UNKNOWN){
        if(p->op==V_DETACH)arms_event(&m->arms,s,p->job,ARM_EV_UNCERTAIN,0,0,q->sent,now);
        return true;
    }
    if(p->op==V_SCOUT&&p->status==V_TARGET){
        /* Estimate exposure pose from local request/receive interval and host frame age.
           Stopped RECHECK is authoritative; no synchronized clocks required. */
        float fraction=elapsed?(float)(elapsed-p->age_ms)/(float)elapsed:0;
        float x=q->field_x+fraction*(m->drive.x_mm-q->field_x);
        float y=q->field_y+fraction*(m->drive.y_mm-q->field_y);
        float yaw=q->yaw+fraction*yaw_diff(m->yaw,q->yaw);
        return accept_scout(m,s,to_field(p->xyz,x,y,yaw));
    }
    if(!m->pick[s].selected||p->job!=m->pick[s].job)return false;
    /* Since a request only accepts a newer exposure, sent is a conservative lower bound. */
    uint32_t stamp=q->sent;
    if(p->op==V_APPROACH&&(p->status==V_TARGET||p->status==V_TARGET_AT_BOTTOM)){
        float b[3],x,z;
        for(int i=0;i<3;i++)b[i]=(float)p->xyz[i];
        FieldFruit f=to_field(p->xyz,m->drive.x_mm,m->drive.y_mm,m->yaw);
        if(!clear_field(m,s,f)||!near_fruit(f,m->pick[s].fruit,m->cfg.reidentify_mm)||
           fabsf(b[0]-m->cfg.origin[s][0])>m->cfg.jaw_x_tol_mm||!travel_ok(m,s,b,&x,&z))return false;
        /* Zero selects continuous height. Its setpoint is the same measured fruit Z. */
        if(p->claw[0]==0 && p->claw[2]!=p->xyz[2])return false;
        FieldFruit aim=f;
        aim.z=p->claw[2];
        if(!clear_field(m,s,aim))return false;
        z=aim.z-m->cfg.origin[s][2];
        if(m->pick[s].pc_mark){
            float requested=m->pick[s].pc_extension_dmm*.1f;
            if(p->claw[0]!=m->pick[s].pc_mark || fabsf(z-m->arms.side[s].target_z)>1.f ||
               fabsf(requested-x)>m->cfg.arms.side[s].tolerance_mm+1.f)return false;
            x=requested;
        }
        if(!arms_approach(&m->arms,s,p->job,(unsigned)p->claw[0],p->status==V_TARGET_AT_BOTTOM,
                          x,z,stamp,now))return false;
        m->pick[s].fruit=f;return true;
    }
    if(p->op==V_AT_FRUIT&&p->status==V_IN_JAW){
        FieldFruit seen=to_field(p->xyz,m->drive.x_mm,m->drive.y_mm,m->yaw);
        if(!near_fruit(seen,m->pick[s].fruit,m->cfg.reidentify_mm))return false;
        return arms_event(&m->arms,s,p->job,ARM_EV_IN_JAW,0,0,stamp,now);
    }
    if(p->op==V_GRIP&&p->status==V_GRIPPED)
        return arms_event(&m->arms,s,p->job,ARM_EV_GRIPPED,0,0,stamp,now);
    if(p->op==V_DETACH&&p->status==V_DETACHED)
        return arms_event(&m->arms,s,p->job,ARM_EV_DETACHED,0,0,stamp,now);
    if(p->op==V_DETACH&&p->status==V_ATTACHED)
        return arms_event(&m->arms,s,p->job,ARM_EV_ATTACHED,0,0,stamp,now);
    if(p->op==V_RELEASE&&p->status==V_RELEASED)
        return arms_event(&m->arms,s,p->job,ARM_EV_RELEASED,0,0,stamp,now);
    return false;
}
