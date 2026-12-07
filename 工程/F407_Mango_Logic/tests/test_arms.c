/* Native host fixture. Each feedback tick reports a measured state and a drive
 * acceptance tag separately, so an echoed command cannot imply arrival. */
#include "../arms.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct { arms_t arms; arm_fb_t fb[2]; uint32_t now; } fixture_t;
static const arms_config_t config={
    {{200,300,25,0,15,10,15,12,0.5f},{200,300,25,0,15,10,15,12,0.5f}},
    2000,1000,200,150,80,false
};

static void feedback(fixture_t *f)
{
    for(unsigned s=0;s<2;s++)for(unsigned i=0;i<3;i++){
        f->fb[s].axis[i].online=true;
        f->fb[s].axis[i].received_ms=f->now;
    }
}

static void tick(fixture_t *f,bool still)
{
    f->now+=10;
    feedback(f);
    arms_step(&f->arms,f->now,still,f->fb);
}

static void settle(fixture_t *f,unsigned s,unsigned i)
{
    arm_axis_fb_t *fb=&f->fb[s].axis[i];
    const arm_command_t *cmd=&f->arms.side[s].cmd[i];
    fb->accepted_serial=cmd->serial;
    fb->stopped=cmd->op!=ARM_VELOCITY_MM_S;
    if(cmd->op==ARM_POSITION_MM||cmd->op==ARM_SET_ORIGIN)fb->position_mm=cmd->value;
    if(i==ARM_CLAW)f->fb[s].claw_is_open=cmd->op==ARM_OPEN;
}

static void closed_loop_tick(fixture_t *f,bool still)
{
    for(unsigned s=0;s<2;s++)for(unsigned i=0;i<3;i++)settle(f,s,i);
    tick(f,still);
}

static void home(fixture_t *f)
{
    memset(f,0,sizeof *f);
    assert(arms_init(&f->arms,&config));
    closed_loop_tick(f,true);
    assert(!arms_clear_to_drive(&f->arms));
    for(unsigned s=0;s<2;s++){
        assert(f->arms.side[s].cmd[ARM_X].can_id==3+s);
        assert(f->arms.side[s].cmd[ARM_Z].can_id==1+s);
        assert(f->arms.side[s].cmd[ARM_CLAW].can_id==5+s);
        assert(f->arms.side[s].cmd[ARM_CLAW].jaw_direction==ARM_JAW_NO_TURN);
        assert(!arms_mark_x(&f->arms,s,false,true,&f->fb[s],f->now));
        assert(!arms_mark_x(&f->arms,s,true,false,&f->fb[s],f->now));
        assert(arms_mark_x(&f->arms,s,true,true,&f->fb[s],f->now));
    }
    closed_loop_tick(f,true);
    f->fb[0].z_lower=true;
    for(unsigned s=0;s<2;s++)assert(arms_home_z(&f->arms,s,true,&f->fb[s],f->now));
    assert(f->arms.side[0].state==ARM_HOME_RELEASE&&f->arms.side[1].state==ARM_HOME_SEEK);
    f->fb[0].z_lower=false;
    closed_loop_tick(f,true);
    f->fb[0].z_lower=f->fb[1].z_lower=true;
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_HOME_BRAKE);
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_ZERO_Z);
    closed_loop_tick(f,true);
    f->fb[0].z_lower=f->fb[1].z_lower=false;
    closed_loop_tick(f,true);
    assert(arms_clear_to_drive(&f->arms));
}

static bool observe(fixture_t *f,unsigned s,uint32_t job,arm_event_t event,uint32_t stamp)
{
    return arms_event(&f->arms,s,job,event,140,180,stamp,f->now);
}

static void reach_to_pull(fixture_t *f,bool finish_pull)
{
    closed_loop_tick(f,false);
    assert(arms_preheight(&f->arms,0,170,f->now));
    assert(arms_start(&f->arms,0,111,135,170,f->now));
    assert(arms_start(&f->arms,1,112,135,170,f->now));
    assert(!arms_clear_to_drive(&f->arms));
    assert(f->arms.side[0].cmd[ARM_X].value==0);
    closed_loop_tick(f,true);
    uint32_t early=f->now;
    for(unsigned i=0;i<8;i++)closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_RECHECK);
    assert(!observe(f,0,111,ARM_EV_TARGET,early));
    assert(!observe(f,0,112,ARM_EV_TARGET,f->now));
    assert(!arms_event(&f->arms,0,111,ARM_EV_TARGET,201,180,f->now,f->now));
    assert(observe(f,0,111,ARM_EV_TARGET,f->now));
    assert(observe(f,1,112,ARM_EV_TARGET_AT_BOTTOM,f->now));
    for(unsigned s=0;s<2;s++){
        assert(f->arms.side[s].cmd[ARM_X].value==140&&f->arms.side[s].cmd[ARM_Z].value==180);
        assert(f->arms.side[s].state==ARM_APPROACH);
        assert(!observe(f,s,111+s,ARM_EV_IN_JAW,f->now));
        settle(f,s,s==0?ARM_X:ARM_Z);
        unsigned moving=s==0?ARM_Z:ARM_X;
        f->fb[s].axis[moving].accepted_serial=f->arms.side[s].cmd[moving].serial;
        f->fb[s].axis[moving].stopped=false;
    }
    tick(f,true);
    for(unsigned s=0;s<2;s++){
        assert(f->arms.side[s].state==ARM_APPROACH&&f->arms.side[s].cmd[ARM_CLAW].op==ARM_OPEN);
        assert(f->arms.side[s].cmd[ARM_CLAW].jaw_direction==ARM_JAW_CCW);
    }
    uint32_t moving_stamp=f->now;
    closed_loop_tick(f,true);
    for(unsigned s=0;s<2;s++){
        assert(f->arms.side[s].state==ARM_AT_FRUIT);
        assert(!observe(f,s,111+s,ARM_EV_IN_JAW,moving_stamp));
        assert(observe(f,s,111+s,ARM_EV_IN_JAW,f->now));
    }
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_GRIP);
    for(unsigned s=0;s<2;s++){
        assert(f->arms.side[s].cmd[ARM_CLAW].jaw_direction==ARM_JAW_CW);
        settle(f,s,ARM_CLAW);
        f->fb[s].claw_is_open=true;
        assert(observe(f,s,111+s,ARM_EV_GRIPPED,f->now));
    }
    tick(f,true);
    for(unsigned s=0;s<2;s++){
        assert(f->arms.side[s].state==ARM_GRIP && !f->arms.side[s].grip_observed);
    }
    assert(!observe(f,0,111,ARM_EV_DETACHED,f->now));
    assert(observe(f,0,111,ARM_EV_GRIPPED,f->now)); /* early picture */
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_GRIP);
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_GRIP);
    for(unsigned s=0;s<2;s++)assert(observe(f,s,111+s,ARM_EV_GRIPPED,f->now));
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_PULL);
    if(!finish_pull)return;
    closed_loop_tick(f,true);
    assert(f->arms.side[0].cmd[ARM_Z].value==165);
    assert(f->arms.side[0].state==ARM_PULL);
}

static void reach(fixture_t *f){reach_to_pull(f,true);}

static void return_when_clear(void)
{
    fixture_t f;
    home(&f);
    reach_to_pull(&f,false);
    for(unsigned s=0;s<2;s++){
        arm_axis_fb_t *z=&f.fb[s].axis[ARM_Z];
        z->accepted_serial=f.arms.side[s].cmd[ARM_Z].serial;
        z->position_mm=168;
        z->stopped=false;
        assert(observe(&f,s,111+s,ARM_EV_DETACHED,f.now));
    }
    tick(&f,true);
    assert(f.arms.side[0].state==ARM_RETRACT);
    assert(f.arms.side[1].state==ARM_FINISH_PULL);
    assert(f.arms.side[1].cmd[ARM_X].value==140);
    assert(f.arms.side[1].cmd[ARM_Z].value==165);
    f.fb[0].claw_is_open=true; /* Unexpected open on the loaded return. */
    tick(&f,true);
    assert(f.arms.side[0].skipped_job==111);
    for(unsigned n=0;n<6;n++)closed_loop_tick(&f,true);
    assert(f.arms.side[0].state==ARM_READY&&f.arms.side[0].completed_job==0);
    assert(f.arms.side[1].completed_job==112&&arms_clear_to_drive(&f.arms));
}

static void home_from_height(bool moving)
{
    fixture_t f={0};
    assert(arms_init(&f.arms,&config));
    f.fb[0].axis[ARM_Z].position_mm=250;
    closed_loop_tick(&f,true);
    assert(arms_mark_x(&f.arms,0,true,true,&f.fb[0],f.now));
    closed_loop_tick(&f,true);
    assert(arms_home_z(&f.arms,0,true,&f.fb[0],f.now));
    for(unsigned n=0;n<3000&&f.arms.side[0].state==ARM_HOME_SEEK;n++){
        if(moving)f.fb[0].axis[ARM_Z].position_mm-=.12f;
        f.fb[0].z_lower=f.fb[0].axis[ARM_Z].position_mm<=0;
        closed_loop_tick(&f,true);
    }
    if(moving){
        assert(f.arms.side[0].state==ARM_HOME_BRAKE&&f.now>20000);
        closed_loop_tick(&f,true);
        assert(f.arms.side[0].state==ARM_ZERO_Z);
    }else{
        assert(f.arms.side[0].error==ARM_ERR_TIMEOUT&&f.now<2100);
    }
}

static void release_at_tree(fixture_t *f)
{
    home(f);reach(f);
    assert(!observe(f,0,111,ARM_EV_ATTACHED,f->now-10));
    assert(observe(f,0,111,ARM_EV_ATTACHED,f->now));
    assert(!observe(f,0,111,ARM_EV_ATTACHED,f->now));
    for(unsigned i=0;i<5;i++)closed_loop_tick(f,true);
    assert(observe(f,0,111,ARM_EV_UNCERTAIN,f->now));
    closed_loop_tick(f,true);
    assert(observe(f,0,111,ARM_EV_ATTACHED,f->now));
    for(unsigned i=0;i<7;i++)closed_loop_tick(f,true);
    assert(observe(f,0,111,ARM_EV_ATTACHED,f->now));
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_PULL); /* occlusion broke first sequence */
    assert(observe(f,0,111,ARM_EV_ATTACHED,f->now));
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_UNPULL&&f->arms.side[0].cmd[ARM_X].value==140);
    assert(f->arms.side[0].cmd[ARM_Z].value==180&&!arms_clear_to_drive(&f->arms));
    assert(!observe(f,0,111,ARM_EV_RELEASED,f->now));
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_OPEN_AT_TREE);
    closed_loop_tick(f,true);
    assert(f->arms.side[0].state==ARM_RELEASE_CHECK);
    assert(!observe(f,0,111,ARM_EV_TARGET,f->now)); /* green alone cannot release */
}

int main(void)
{
    home_from_height(true);
    home_from_height(false);
    return_when_clear();
    fixture_t f;
    home(&f);
    /* The physical jaw is already open under HOLD after a handover. Stowing
     * must wait for standstill without issuing another relative open stroke. */
    for(unsigned s=0;s<2;s++){
        f.arms.side[s].state=ARM_STOW;
        f.arms.side[s].cmd[ARM_CLAW].op=ARM_HOLD;
        f.arms.side[s].cmd[ARM_CLAW].jaw_direction=ARM_JAW_NO_TURN;
        f.fb[s].claw_is_open=true;
        f.fb[s].axis[ARM_CLAW].stopped=false;
    }
    tick(&f,true);
    for(unsigned s=0;s<2;s++){
        assert(f.arms.side[s].state==ARM_STOW && f.arms.side[s].cmd[ARM_CLAW].op==ARM_HOLD);
        f.fb[s].axis[ARM_CLAW].stopped=true;
    }
    tick(&f,true);
    for(unsigned s=0;s<2;s++)
        assert(f.arms.side[s].state==ARM_READY && f.arms.side[s].cmd[ARM_CLAW].op==ARM_HOLD);
    arm_screw_t drive={8,2,3200,65536,-1}; /* test fixture, not a real spec */
    int32_t steps;
    float displacement,rpm;
    assert(arms_mm_to_steps(&drive,4,&steps)&&steps==-3200);
    assert(arms_counts_to_mm(&drive,-65536,&displacement)&&displacement==4);
    assert(arms_mm_s_to_rpm(&drive,20,&rpm)&&rpm==-300);
    drive.lead_mm=0;
    assert(!arms_mm_to_steps(&drive,4,&steps));
    home(&f);
    reach(&f);
    assert(!observe(&f,1,111,ARM_EV_DETACHED,f.now));
    assert(observe(&f,0,111,ARM_EV_DETACHED,f.now));
    closed_loop_tick(&f,true);
    assert(f.arms.side[0].state==ARM_RETRACT);
    assert(f.arms.side[1].state==ARM_PULL);
    /* Left returns below calibrated clearance, but the right claw is attached. */
    settle(&f,0,ARM_Z);
    f.fb[0].axis[ARM_X].accepted_serial=f.arms.side[0].cmd[ARM_X].serial;
    f.fb[0].axis[ARM_X].position_mm=8;
    f.fb[0].axis[ARM_X].stopped=false;
    tick(&f,true);
    assert(f.arms.side[0].cleared&&!arms_clear_to_drive(&f.arms));
    assert(f.arms.side[0].cmd[ARM_CLAW].op==ARM_CLOSE);
    assert(observe(&f,1,112,ARM_EV_DETACHED,f.now));
    closed_loop_tick(&f,true);
    assert(f.arms.side[0].state==ARM_DROP&&f.arms.side[1].state==ARM_RETRACT);
    closed_loop_tick(&f,true);
    assert(arms_clear_to_drive(&f.arms));
    closed_loop_tick(&f,false);
    closed_loop_tick(&f,false);
    closed_loop_tick(&f,false);
    assert(f.arms.side[0].completed_job==111&&f.arms.side[1].completed_job==112);
    assert(f.arms.side[0].state==ARM_READY&&f.arms.side[1].state==ARM_READY);
    assert(!arms_start(&f.arms,0,111,180,180,f.now));

    home(&f);reach(&f);
    f.fb[1].claw_is_open=true;
    tick(&f,true);
    assert(f.arms.side[1].error==ARM_ERR_FEEDBACK && f.arms.side[1].cmd[ARM_Z].op==ARM_HOLD);

    home(&f);reach(&f);
    f.now+=1001;tick(&f,true);
    assert(f.arms.side[0].error==ARM_ERR_TIMEOUT&&!arms_clear_to_drive(&f.arms));
    assert(f.arms.side[0].cmd[ARM_Z].op==ARM_HOLD&&f.arms.side[0].cmd[ARM_X].op==ARM_HOLD);
    assert(!arms_recover(&f.arms,0,true,false,f.now));
    assert(arms_recover(&f.arms,0,true,true,f.now));
    assert(f.arms.side[0].state==ARM_UNREFERENCED);

    home(&f);reach(&f);
    assert(observe(&f,0,111,ARM_EV_FAILED,f.now));
    assert(f.arms.side[0].error==ARM_ERR_VISION);
    tick(&f,false);
    assert(f.arms.side[1].error==ARM_ERR_BASE_MOVING);
    home(&f);
    f.fb[0].z_lower=f.fb[0].z_upper=true;tick(&f,true);
    assert(f.arms.side[0].error==ARM_ERR_LIMIT);
    f.now+=201;
    arms_step(&f.arms,f.now,true,f.fb);
    assert(f.arms.side[1].error==ARM_ERR_FEEDBACK);
    /* Directional limit: upper active permits descent, then blocks ascent.
     * Lower active blocks a new pull in the same output cycle. */
    home(&f);
    f.fb[0].z_upper=true;
    assert(arms_preheight(&f.arms,0,10,f.now));tick(&f,true);
    assert(f.arms.side[0].error==ARM_ERR_NONE);
    closed_loop_tick(&f,true);
    assert(arms_preheight(&f.arms,0,80,f.now));tick(&f,true);
    assert(f.arms.side[0].error==ARM_ERR_LIMIT);
    home(&f);reach(&f);
    f.fb[0].axis[ARM_Z].position_mm=179;f.fb[0].z_lower=true;
    tick(&f,true);
    assert(f.arms.side[0].error==ARM_ERR_LIMIT);

    home(&f);
    for(unsigned s=0;s<2;s++)assert(arms_start(&f.arms,s,222+s,100,100,f.now));
    for(unsigned i=0;i<9;i++)closed_loop_tick(&f,true);
    assert(f.arms.side[0].state==ARM_RECHECK);
    assert(observe(&f,0,222,ARM_EV_FAILED,f.now));
    assert(f.arms.side[0].skipped_job==222&&f.arms.side[0].cleared);
    f.now+=1001;closed_loop_tick(&f,true);
    assert(f.arms.side[1].skipped_job==223&&arms_clear_to_drive(&f.arms));
    release_at_tree(&f);
    assert(!observe(&f,0,112,ARM_EV_RELEASED,f.now));
    assert(!observe(&f,0,111,ARM_EV_RELEASED,f.now-10));
    assert(observe(&f,0,111,ARM_EV_RELEASED,f.now));
    tick(&f,true);
    assert(f.arms.side[0].state==ARM_ABORT_RETRACT&&!f.arms.side[0].cleared);
    closed_loop_tick(&f,true);
    assert(f.arms.side[0].skipped_job==111&&f.arms.side[0].completed_job==0);
    assert(f.arms.side[0].cleared&&!arms_clear_to_drive(&f.arms));
    release_at_tree(&f);f.now+=1001;tick(&f,true);
    assert(f.arms.side[0].state==ARM_FAULT&&!arms_clear_to_drive(&f.arms));
    assert(f.arms.side[0].cmd[ARM_X].op==ARM_HOLD&&f.arms.side[0].skipped_job==0);
    puts("arms: zeroing, travel/ACK, stop dwell, paired picking, detachment, in-motion deposit, limits and timeouts passed");
    return 0;
}
