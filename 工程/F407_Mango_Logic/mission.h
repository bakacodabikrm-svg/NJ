#ifndef MANGO_MISSION_H
#define MANGO_MISSION_H
#include "arms.h"
#include "nav.h"
#include "wire.h"

typedef struct {
    NavConfig nav;
    arms_config_t arms;
    float origin[2][3]; /* measured body XYZ of centre of grip with both slides at zero */
    float approach_mm, jaw_x_tol_mm, reidentify_mm;
    float ridge_top_mm, tool_below_mm, tool_side_mm, tool_foreaft_mm;
    /* Z zero is the ground plane; extents include the carried fruit and loaded rod. */
    uint32_t poll_ms, reply_ms;
    float pc_mark_z_mm[2][2]; /* measured body Z at high/low marks for compact PC targets */
} MissionConfig;
typedef struct { float x,y,z; } FieldFruit;
typedef struct {
    bool active;
    uint32_t sent;
    VisionPacket request;
    float field_x,field_y,yaw;
    int lane;
} VisionQuery;
typedef struct {
    bool selected;
    FieldFruit fruit;
    uint32_t job;
    uint8_t pc_mark;
    int16_t pc_extension_dmm;
} PickSide;
typedef struct {
    MissionConfig cfg;
    Nav nav;
    NavOutput drive;
    arms_t arms;
    VisionQuery query[2];
    PickSide pick[2];
    FieldFruit queued_fruit;
    unsigned queued_side;
    bool queued;
    struct { FieldFruit fruit; int lane; } tried[24];
    unsigned tried_count,tried_next,unload_cycles[2];
    uint32_t seq,next_job,last_poll[2],counted[2],start_ms;
    bool running,armed_start,expired,group_started,pose_valid;
    bool stationary;
    uint32_t last_tick_ms;
    float yaw;
} Mission;

bool mission_init(Mission *m,const MissionConfig *cfg);
/* Trigger once locally on referee start. Complete verified X and Z homing at rest.
   The first nav motion waits until both arms report READY. No pre-start motor moves. */
bool mission_start(Mission *m,float measured_yaw,uint32_t now);
/* Bench pick at a known field pose. tick uses measured chassis standstill;
   this mode never starts a route or sends a chassis motion request. */
bool mission_start_stationary(Mission *m,float field_x_mm,float field_y_mm,float field_yaw,uint32_t now);
void mission_tick(Mission *m,const NavInput *motion,const arm_fb_t fb[2]);
/* After tick, send at most one new request per side if returned true. */
bool mission_request(Mission *m,unsigned side,const arm_fb_t *feedback,uint32_t now,VisionPacket *p);
bool mission_reply(Mission *m,const VisionPacket *p,uint32_t now);
/* PcPickSubmit callback, executed in the mission's foreground context. */
uint8_t mission_submit_pc_pick(void *controller,const VisionPacket *target,uint32_t now);
#endif
