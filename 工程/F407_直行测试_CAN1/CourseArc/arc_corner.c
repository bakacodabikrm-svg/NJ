#include "arc_corner.h"
#include <math.h>

static const float half_pi=1.57079632679f;

static float limit(float v,float lo,float hi) {
    return fminf(hi,fmaxf(lo,v));
}

float arc_radius(float left_mm,float yaw_deg) {
    if (!(left_mm>=65.f && left_mm<400.f && fabsf(yaw_deg)<=5.f)) return 0;
    /* Keep 20 mm at the ridge, allow 8 mm error in the left wall fix and
       1.5 degrees of additional yaw. Dimensions include the exposed wheels. */
    float yaw=(fabsf(yaw_deg)+1.5f)*.01745329252f;
    float c=cosf(yaw), s=sinf(yaw);
    float half_width=140.f*c+125.f*s, half_length=125.f*c+140.f*s;
    float dx=400.f-20.f-half_width-(120.f+left_mm+8.f);
    float dy=400.f-20.f-half_length-(115.f+75.f);
    if (dx<=0 || dy<=0) return 0;
    /* At the limiting radius the circle touches the inner corner of the
       forbidden region for the vehicle centre: (R-dx)^2+(R-dy)^2=R^2. */
    float radius=fminf(130.f,dx+dy+sqrtf(2.f*dx*dy));
    return radius>=85.f ? radius : 0;
}

void arc_begin(ArcCorner *a,float radius,float end_forward,float start_right) {
    *a=(ArcCorner){.radius=radius,.end_forward=end_forward,.start_right=start_right};
}

/* The motor velocity loop has its own lag. Shape the input acceleration as
   well as the velocity so encoder updates cannot create a step in the demand. */
static void track_speed(float goal,float dt,float *speed,float *accel) {
    float error=goal-*speed;
    float requested=limit(error/.095f,-740.f,660.f);
    float next=*accel+limit(requested-*accel,-3500.f*dt,3500.f*dt);
    float delta=.5f*(*accel+next)*dt;
    if ((error>=0.f && delta>=error) || (error<=0.f && delta<=error)) {
        *speed=goal;
        *accel=0.f;
    } else {
        *speed+=delta;
        *accel=next;
    }
}

bool arc_follow(ArcCorner *a,float forward,float right,float measured_fwd,
                float measured_right,float dt,float *cmd_fwd,float *cmd_right) {
    *cmd_fwd=*cmd_right=0;
    if (!(a->radius>=85.f && a->radius<=130.f)) return false;
    dt=limit(dt,0.f,.05f);
    float r=a->radius, remaining=a->end_forward-forward;
    float f=r-remaining, x=right-a->start_right;
    float cruise=fminf(250.f,sqrtf(460.f*r));
    if (!a->initialized) {
        a->command_forward=limit(measured_fwd,0.f,cruise);
        a->command_right=limit(measured_right,0.f,cruise);
        a->initialized=true;
    }
    if (!a->feedback_ready) {
        a->filtered_f=measured_fwd;
        a->filtered_r=measured_right;
        a->feedback_ready=true;
    }
    float gain=dt/(.12f+dt);
    a->filtered_f+=gain*(measured_fwd-a->filtered_f);
    a->filtered_r+=gain*(measured_right-a->filtered_r);

    /* Use the physical centre of the robot to advance the tangent. Limit the
       phase rate; an odometry packet or an optical endpoint correction never
       rotates the command vector in one control tick. */
    float observed=atan2f(fmaxf(0.f,f),fmaxf(0.f,r-x));
    if (x>=r && f>0.f) observed=half_pi;
    a->angle+=limit(observed-a->angle,0.f,1.35f*cruise*dt/r);
    float sn=sinf(a->angle), cs=cosf(a->angle);
    float tangent_v=limit(a->filtered_f*cs+a->filtered_r*sn,0.f,cruise);
    float lead=limit(.15f*tangent_v/r,0.f,.36f);
    float lead_angle=fminf(half_pi,a->angle+lead);
    float desired_r=cruise*sinf(lead_angle);
    if (f<0.f) desired_r=0.f;
    if (remaining>50.f && f>=0.f) {
        float on_arc=r-sqrtf(fmaxf(0.f,r*r-f*f));
        float ahead=fmaxf(0.f,x-on_arc-4.f);
        desired_r=fmaxf(0.f,desired_r-4.f*ahead);
    }

    /* Reserve a first-order coasting distance, then budget the remaining
       distance for deceleration. Apply this envelope before acceleration
       shaping. A positive landing correction keeps the tangent reachable
       when slip or a front range update moves its estimated position. */
    float room=fmaxf(0.f,remaining-3.f);
    float coast=650.f*.38f;
    float envelope=sqrtf(coast*coast+1300.f*room)-coast;
    float landing=limit(2.7f*room,0.f,95.f);
    float feed=fmaxf(landing,cruise*cosf(lead_angle));
    float desired_f=limit(fminf(feed,envelope),0.f,cruise);

    track_speed(desired_f,dt,&a->command_forward,&a->accel_f);
    track_speed(desired_r,dt,&a->command_right,&a->accel_r);
    if (a->command_forward<0.f) {
        a->command_forward=0.f;
        a->accel_f=0.f;
    }
    *cmd_fwd=a->command_forward;
    *cmd_right=a->command_right;
    return x>=r-5.f && remaining>=-12.f && remaining<=18.f && *cmd_fwd<=30.f &&
           fabsf(a->filtered_f)<=35.f && a->filtered_r>=70.f && *cmd_right>=70.f;
}
