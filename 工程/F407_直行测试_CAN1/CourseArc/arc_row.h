#ifndef ARC_ROW_H
#define ARC_ROW_H

#include "nav.h"

typedef struct {
    uint32_t stamp;
    float mm, towards;
    bool initialized;
} ArcRowFace;

typedef struct {
    float speed, forward_trim, gap_mm;
    const char *reason;
    float nominal_end, forward_origin;
    float right_accel, trim_accel, forward_rate, half_gap;
    float reference_pos, reference_ray, tracked_at;
    float previous_end, previous_range, sensed_end, free_until, last_seen_at;
    uint32_t right_stamp;
    unsigned near_frames, far_frames;
    bool initialized, reference_valid, tracking, previous_valid, close_barrier, terminal;
    unsigned flank_hold;
    ArcRowFace faces[2];
} ArcRow;

void arc_row_begin(ArcRow *row, float initial_right_speed, float right_end_coord,
                   float forward_at_handoff);
/* right and forward are signed field-frame positions at the odometry timestamp.
   Outputs use these same axes. The caller confirms stationary wheel feedback
   after the function requests a stop at the end wall. */
bool arc_row_tick(ArcRow *row, const NavInput *in, const NavRange rays[4],
                  float right, float forward, float measured_right, float measured_fwd,
                  float dt, float *cmd_right, float *cmd_fwd);

#endif
