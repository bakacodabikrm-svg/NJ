#ifndef ARC_ENTRY_H
#define ARC_ENTRY_H
#include "nav.h"
#include "arc_corner.h"
#include "arc_row.h"

typedef struct {
    float fwd, right, radius, end_forward, left_mm;
    const char *reason;
    float accel, candidate_end, candidate_position, candidate_range, observed_end;
    uint32_t front_stamp, left_stamp, fix_stamp;
    unsigned candidate_count, short_count, blocked_count;
    uint32_t right_stamp;
    bool have_fix;
} ArcEntry;
void arc_entry_begin(ArcEntry *a);
bool arc_entry_tick(ArcEntry *a,const NavInput *in,const NavRange r[4],
                    float forward_now,float vf,float yaw_deg,float dt);
typedef struct {
    ArcEntry entry;
    ArcCorner corner;
    ArcRow row;
    float forward,right,peak_f,peak_r,measured_f,measured_r,right_end,wall_at_tangent;
    float previous_wall;
    uint32_t bend_ms,front_ms;
    unsigned phase;
    bool all_rays, previous_valid;
    int exit_front, exit_right_speed;
    const char *reason;
} ArcRoute;
int arc_route_tick(ArcRoute *a,const NavInput *in,const NavRange r[4],
                   float vf,float vr,float yaw,float dt);
#endif
