#include "bench_profile.h"

MissionConfig bench_profile(void){
    MissionConfig c={0};
    c.nav=nav_default_config();
    for(unsigned side=0;side<2;side++){
        arm_geometry_t *g=&c.arms.side[side];
        g->x_max=200;g->z_max=300;                  /* user-specified slide travel */
        g->z_standby=35;g->x_bin=0;g->z_bin=20;    /* fixture: collection bin */
        g->x_clear=10;g->pull_mm=18;               /* fixture: loaded claw and joint */
        g->home_speed_mm_s=12;g->tolerance_mm=.7f;
        c.origin[side][0]=0;
        c.origin[side][1]=side==ARM_LEFT?95:-95;
        c.origin[side][2]=180;
    }
    c.approach_mm=290;c.jaw_x_tol_mm=14;c.reidentify_mm=32;
    c.poll_ms=35;c.reply_ms=160;
    c.arms.motion_timeout_ms=8000;c.arms.observation_timeout_ms=2300;
    c.arms.feedback_ttl_ms=200;c.arms.vision_ttl_ms=190;c.arms.still_dwell_ms=80;
    c.ridge_top_mm=120;c.tool_below_mm=45;c.tool_side_mm=35;c.tool_foreaft_mm=40;
    return c;
}
