#include "../bench_profile.h"
#include "../pc_pick.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if(!(x)){printf("FAIL line %d: %s\n",__LINE__,#x);return 1;} }while(0)
#include "field_fixture.h"

static int round_mm(float v){return (int)(v<0?v-.5f:v+.5f);}
static int framing(void){
    static const uint8_t gold[WIRE_SIZE]={0xa5,0x5a,2,2,1,2,0x12,0x34,0x56,0x78,
        0x44,0x33,0x22,0x11,0xf3,0xff,0xe0,0xfe,0x8d,1,9,0,0xb6,0xff,0xb4,0,45,0,0x3e,0x66};
    VisionPacket p={2,1,2,0x78563412,0x11223344,{-13,-288,397},{9,-74,180},45},out={0};
    VisionParser v={0};uint8_t bytes[WIRE_SIZE];unsigned frames=0;
    wire_encode(bytes,&p);CHECK(memcmp(gold,bytes,WIRE_SIZE)==0);
    for(int i=0;i<12;i++)CHECK(!wire_feed(&v,gold[i],&out));
    for(int i=0;i<WIRE_SIZE;i++)CHECK(!wire_feed(&v,(uint8_t)(gold[i]^(i==9)),&out));
    for(int i=0;i<WIRE_SIZE;i++)frames+=wire_feed(&v,gold[i],&out);
    CHECK(frames==1&&out.xyz[1]==-288&&out.seq==p.seq&&out.job==p.job);
    p.status=V_TARGET_AT_BOTTOM;
    wire_encode(bytes,&p);
    for(int i=0;i<WIRE_SIZE;i++)frames+=wire_feed(&v,bytes[i],&out);
    CHECK(frames==2&&out.status==V_TARGET_AT_BOTTOM);
    return 0;
}
typedef struct {int lane,side;float x,z;bool used;} FixtureFruit;
static void hardware(Mission *m,arm_fb_t f[2],uint32_t now){
    for(int s=0;s<2;s++){
        for(int i=0;i<3;i++){
            arm_axis_fb_t *a=&f[s].axis[i];
            arm_command_t *c=&m->arms.side[s].cmd[i];
            a->online=true;a->received_ms=now;a->accepted_serial=c->serial;
            float goal=c->op==ARM_POSITION_MM?c->value:a->position_mm;
            float dx=goal-a->position_mm;
            float step=fminf(fabsf(dx),2.f);
            a->position_mm+=copysignf(step,dx);
            a->stopped=fabsf(dx)<2.001f;
            if(c->op==ARM_SET_ORIGIN){a->position_mm=0;a->stopped=true;}
            if(c->op==ARM_VELOCITY_MM_S){a->position_mm+=.01f*c->value;a->stopped=false;}
            if(c->op==ARM_OPEN)f[s].claw_is_open=true;
            if(c->op==ARM_CLOSE)f[s].claw_is_open=false;
        }
        f[s].z_lower=f[s].axis[1].position_mm<=0;f[s].z_upper=false;
    }
}
static int course(float stagger_mm,unsigned expected_pair_stops,bool skewed_stop){
    FixtureFruit fruits[]={{0,0,950,335,0},{1,0,1900,355,0},{1,1,1900,365,0},
      {2,0,920,340,0},{2,1,1800,390,0},{3,1,1400,340,0},{4,0,1800,365,0},
      {4,1,1800,385,0},{5,0,1500,360,0},{6,1,1800,335,0}};
    fruits[2].x+=stagger_mm; /* Opposite lane-1 fruits need slightly different X stops. */
    unsigned pair_stops=0;
    bool split_at_stop=false;
    Mission m;MissionConfig c=bench_profile();NavInput in={0};arm_fb_t fb[2]={0};
    const char *trace_path=getenv("MANGO_TEST_TRACE");
    FILE *trace=trace_path&&stagger_mm==0?fopen(trace_path,"w"):NULL;
    if(trace)fputs("ms,x_mm,y_mm,phase,lane,left_state,right_state\n",trace);
    float x=200,y=-500;in.yaw_ok=in.odom_ok=true;in.yaw_deg=172;
    CHECK(mission_init(&m,&c));CHECK(mission_start(&m,172,0));
    bool saw_double=false,ran_while_unloading=false,saw_offset=false;unsigned opposite_stops=0;int visited=0;
    VisionPacket pending[2];bool waiting[2]={false,false};int active[2]={-1,-1};
    for(unsigned tick=0;tick<=30000;tick++){
        uint32_t now=tick*10;in.x_mm=x;in.y_mm=y;in.now_ms=now;
        ranges(&c.nav,&in,x,y);hardware(&m,fb,now);
        if(tick==1){
            for(int s=0;s<2;s++)CHECK(arms_mark_x(&m.arms,s,true,true,&fb[s],now));
        }
        /* An accepted parking pose can be 4.5 mm off-centre and yawed 1.1 deg.
           This puts one physical jaw plane outside tolerance for a paired stop. */
        bool skew=skewed_stop&&!split_at_stop&&m.nav.lane==1&&
                  m.pick[0].selected&&m.pick[1].selected&&
                  fabsf(m.drive.x_mm-m.nav.pick_x)<=5&&fabsf(in.vx_mm_s)<=6;
        if(skew){in.x_mm=m.nav.pick_x+4.5f-m.nav.ox;in.yaw_deg=170.9f;}
        bool picking_before=m.group_started;
        mission_tick(&m,&in,fb);
        if(skew){
            CHECK(m.group_started&&m.queued&&m.queued_side==ARM_LEFT);
            split_at_stop=true;in.yaw_deg=172;
        }
        if(m.nav.lane==1&&!picking_before&&m.group_started)pair_stops++;
        if(trace&&tick%5==0)fprintf(trace,"%u,%.2f,%.2f,%d,%d,%d,%d\n",now,x,y,
            (int)m.nav.phase,m.nav.lane,(int)m.arms.side[0].state,(int)m.arms.side[1].state);
        if(m.nav.phase==NAV_ROW)visited|=1<<m.nav.lane;
        for(unsigned s=0;s<2;s++){
            if(waiting[s]){
                VisionPacket ans=pending[s];ans.status=V_UNKNOWN;ans.age_ms=0;
                int idx=active[s];
                if(ans.op==V_SCOUT){
                    float nearest=1000000;idx=-1;
                    for(int j=0;j<10;j++)if(!fruits[j].used&&fruits[j].side==(int)s&&fruits[j].lane==m.nav.lane){
                        float distance=(fruits[j].x-x)*m.nav.dir;
                        if(distance>=-12&&distance<=c.approach_mm&&distance<nearest){nearest=distance;idx=j;}
                    }
                    active[s]=idx;
                }
                if(idx>=0){
                    ans.xyz[0]=(int16_t)round_mm(fruits[idx].x-x);
                    float gap=(idx==0||idx==6||idx==7)?312.f:250.f;
                    ans.xyz[1]=(int16_t)round_mm(200+700*fruits[idx].lane+(s?-gap:gap)-y);
                    ans.xyz[2]=(int16_t)fruits[idx].z;
                    if(ans.op==V_SCOUT)ans.status=V_TARGET;
                    if(ans.op==V_APPROACH){
                        ans.status=s==ARM_RIGHT?V_TARGET_AT_BOTTOM:V_TARGET;
                        ans.claw[0]=s==ARM_LEFT?0:(ans.xyz[2]>=360?1:2);
                        ans.claw[2]=ans.claw[0]==0?ans.xyz[2]:(ans.claw[0]==1?370:340);
                    }
                    if(ans.op==V_AT_FRUIT)ans.status=V_IN_JAW;
                    if(ans.op==V_GRIP)ans.status=V_GRIPPED;
                    if(ans.op==V_DETACH && fb[s].axis[ARM_Z].stopped)ans.status=V_DETACHED;
                }
                VisionPacket wrong=ans;wrong.seq++;
                CHECK(!mission_reply(&m,&wrong,now));
                wrong=ans;wrong.side=(uint8_t)(1u-s);
                CHECK(!mission_reply(&m,&wrong,now));
                wrong=ans;wrong.age_ms=500;
                CHECK(!mission_reply(&m,&wrong,now));
                (void)mission_reply(&m,&ans,now);
                if(m.arms.side[s].state==ARM_APPROACH){
                    CHECK(m.arms.side[s].return_at_bottom==(s==ARM_RIGHT));
                    CHECK(m.arms.side[s].target_z==ans.claw[2]-m.cfg.origin[s][2]);
                    CHECK(m.arms.side[s].cmd[ARM_Z].fruit_mark==ans.claw[0]);
                }
                CHECK(!mission_reply(&m,&ans,now)); /* replay cannot advance a mechanism twice */
                if(idx>=0 && ans.status==V_DETACHED && m.arms.side[s].detached_observed)fruits[idx].used=true;
                waiting[s]=false;
            }
            if(mission_request(&m,s,&fb[s],now,&pending[s]))waiting[s]=true;
        }
        if(m.arms.side[0].state==ARM_GRIP&&m.arms.side[1].state==ARM_GRIP)saw_double=true;
        if(m.nav.lane==0&&m.arms.side[0].state==ARM_GRIP&&y>215)saw_offset=true;
        if(m.nav.lane==4)for(unsigned s=0;s<2;s++)
            if(m.arms.side[s].state==ARM_GRIP&&(s?3000-y:y-3000)>15)opposite_stops|=1u<<s;
        bool moving=fabsf(m.drive.vx_mm_s)+fabsf(m.drive.vy_mm_s)>0.01f;
        if(moving){
            CHECK(arms_clear_to_drive(&m.arms));
            for(int s=0;s<2;s++)if(m.arms.side[s].state==ARM_TO_BIN||m.arms.side[s].state==ARM_DROP)
                ran_while_unloading=true;
        }
        x+=m.drive.vx_mm_s*.01f;y+=m.drive.vy_mm_s*.01f;
        wheel_feedback(&c.nav, &m.drive, &in);
        CHECK(geometry(&c.nav,x,y)==0);
        for(int s=0;s<2;s++)CHECK(m.arms.side[s].state!=ARM_FAULT);
        if(m.nav.phase==NAV_DONE){
            CHECK(m.unload_cycles[0]+m.unload_cycles[1]==10&&visited==127);
            CHECK(saw_offset&&opposite_stops==3&&ran_while_unloading&&y+c.nav.body_width/2<0);
            printf("Integrated course: 7/7, 10 simulated unloads, pair separation %.0f mm, "
                   "pair stops %u, return %.2fs\n",stagger_mm,pair_stops,now*.001);
            CHECK(pair_stops==expected_pair_stops&&saw_double==(pair_stops==1)&&split_at_stop==skewed_stop);
            if(trace)fclose(trace);
            return 0;
        }
    }
    puts("course timeout");return 1;
}
static int pc_target_at_rest(unsigned side){
    Mission m;
    MissionConfig c=bench_profile();
    c.pc_mark_z_mm[side][0]=370;c.pc_mark_z_mm[side][1]=340;
    CHECK(mission_init(&m,&c));
    CHECK(mission_start_stationary(&m,1400,1400,0,0));
    arm_fb_t fb[2]={0};
    NavInput in={0}; in.odom_ok=true;in.yaw_ok=true;
    /* Simulate the existing homed, stowed hardware task. */
    for(unsigned s=0;s<2;s++){
        m.arms.side[s].state=ARM_READY;m.arms.side[s].cleared=true;
        m.arms.side[s].cmd[ARM_Z].op=ARM_POSITION_MM;
        m.arms.side[s].cmd[ARM_CLAW].op=ARM_OPEN;
    }
    for(unsigned n=1;n<=12;n++){
        in.now_ms=n*10;hardware(&m,fb,in.now_ms);mission_tick(&m,&in,fb);
    }
    PcPickReceiver receiver={0};
    VisionPacket p={0};
    p.op=V_PC_PICK;p.side=(uint8_t)side;p.job=p.seq=123;p.status=V_TARGET;
    p.claw[0]=side?2:1;p.claw[1]=1234;p.claw[2]=side?340:370;
    p.xyz[1]=side?-218:218;p.xyz[2]=p.claw[2];
    VisionPacket measured=p;
    if(side){p.status=V_MARK_LENGTH;memset(p.xyz,0,sizeof p.xyz);p.claw[2]=0;}
    VisionPacket a=pc_pick_receive(&receiver,&p,120,true,&m,mission_submit_pc_pick);
    CHECK(a.status==V_PICK_STARTED);
    uint32_t job=m.pick[side].job;
    CHECK(pc_pick_receive(&receiver,&p,121,true,&m,mission_submit_pc_pick).status==V_PICK_STARTED);
    CHECK(m.pick[side].job==job);
    p.claw[1]++;
    CHECK(pc_pick_receive(&receiver,&p,122,true,&m,mission_submit_pc_pick).status==V_PICK_INVALID);
    p.claw[1]--;
    bool checked=false,closed=false,pulled=false;
    for(unsigned n=13;n<750;n++){
        in.now_ms=n*10;hardware(&m,fb,in.now_ms);mission_tick(&m,&in,fb);
        for(unsigned w=0;w<4;w++)CHECK(m.drive.rpm[w]==0);
        arm_side_t *arm=&m.arms.side[side];
        if(arm->state==ARM_APPROACH){
            CHECK(fabsf(arm->cmd[ARM_X].value-123.4f)<.001f);
            CHECK(arm->cmd[ARM_Z].top_cw_deg==(side?11000:1000));
            CHECK(arm->cmd[ARM_X].can_id==3+side);checked=true;
        }
        if(arm->state==ARM_GRIP)closed=true;
        if(arm->state==ARM_PULL)pulled=true;
        VisionPacket req;
        if(mission_request(&m,side,&fb[side],in.now_ms,&req)){
            memcpy(req.xyz,measured.xyz,sizeof req.xyz);
            if(req.op==V_APPROACH){memcpy(req.claw,measured.claw,sizeof req.claw);req.status=V_TARGET;}
            else if(req.op==V_AT_FRUIT)req.status=V_IN_JAW;
            else if(req.op==V_GRIP)req.status=V_GRIPPED;
            else if(req.op==V_DETACH)req.status=V_DETACHED;
            else return 1;
            CHECK(mission_reply(&m,&req,in.now_ms));
        }
        if(arm->completed_job==job){CHECK(checked&&closed&&pulled);return 0;}
    }
    return 1;
}
static void console_reply(void *uart,const char *line){
    fputs(line,(FILE *)uart);fflush((FILE *)uart);
}
int main(int argc,char **argv){
    if(argc==2 && !strcmp(argv[1],"--console-fixture")){
        PcPickReceiver r={0};PcPickPort port={0};char line[96];
        port.uart=stdout;port.write=console_reply;
        while(fgets(line,sizeof line,stdin)){
            line[strcspn(line,"\r\n")]=0;
            pc_pick_line(&r,&port,line,0,true);
        }
        return 0;
    }
    CHECK(pc_target_at_rest(0)==0);
    CHECK(pc_target_at_rest(1)==0);
    CHECK(framing()==0);
    CHECK(course(0,1,false)==0);
    CHECK(course(16,1,false)==0);
    CHECK(course(18,1,false)==0);
    CHECK(course(28,2,false)==0);
    CHECK(course(16,2,true)==0);
    return 0;
}
