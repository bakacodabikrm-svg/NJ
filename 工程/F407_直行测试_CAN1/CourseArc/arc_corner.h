#ifndef ARC_CORNER_H
#define ARC_CORNER_H

#include <stdbool.h>

/* Fixed chassis heading. Position in mm, speed in mm/s, angle in radians. */
typedef struct {
    float radius, angle, end_forward, start_right;
    float command_forward, command_right;
    float accel_f, accel_r, filtered_f, filtered_r;
    bool initialized, feedback_ready;
} ArcCorner;

/* left_mm is the valid left window range immediately before starting the arc. */
float arc_radius(float left_mm,float yaw_deg);
void arc_begin(ArcCorner *a,float radius,float end_forward,float start_right);
bool arc_follow(ArcCorner *a,float forward,float right,float measured_fwd,
                float measured_right,float dt,float *cmd_fwd,float *cmd_right);

#endif
