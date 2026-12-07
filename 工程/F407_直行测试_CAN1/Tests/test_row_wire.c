#include <assert.h>
#include <stdio.h>
#include "row_wire.h"

static unsigned plans, picks, skips, starts, retargets, fines;
static VisionPacket last;
static RowWire w;
static RowSnapshot s;
static bool plan(uint32_t id,int32_t mm) { assert(id && mm==(s.auto_pick_jog ? 70100 : 800)); ++plans; return true; }
static bool pick(uint8_t mark,uint16_t stroke,uint16_t lift_deg,uint32_t now) {
    assert(((mark==2 && lift_deg==0) || (mark==3 && lift_deg==5473)) && stroke==1500 && now==s.board_ms);
    ++picks; return true;
}
static bool skip(void) { ++skips; return true; }
static bool ready(void) { ++starts; return true; }
static bool retarget(int32_t stop,uint8_t lean_mm) { assert(stop==70108 && lean_mm==35); ++retargets; return true; }
static bool fine(int32_t stop) { assert(stop==70092); ++fines; return true; }
static void send(const VisionPacket *p) {
    VisionParser parser={0};
    uint8_t b[WIRE_SIZE];
    wire_encode(b,p);
    for (unsigned i=0;i<WIRE_SIZE;++i) assert(wire_feed(&parser,b[i],&last)==(i+1==WIRE_SIZE));
}
static RowWireIO io={plan,pick,skip,ready,send,retarget,fine};
static void req(VisionPacket p,RowReply reply) {
    assert(row_wire_request(&w,&io,&s,&p));
    assert(last.op==V_ROW_RECEIPT && last.seq==p.seq && last.job==p.job &&
           last.claw[0]==p.op && last.status==reply);
}
int main(void) {
    s.run_id=100; s.board_ms=2000; s.direction=-1; s.phase=RW_WAIT; s.pose_valid=true;
    row_wire_begin(&w,s.run_id);
    VisionPacket p={0};
    p.job=s.run_id; p.op=V_ROW_READY;
    s.right_trigger=true;
    row_wire_publish(&io,&s);
    assert(last.op==V_ROW_STATE_RIGHT_TRIGGER && last.job==s.run_id && last.status==RW_WAIT && last.claw[2]==-1);
    req(p,RW_NOT_READY);
    p.op=V_ROW_READY_RIGHT; req(p,RW_ACCEPTED); assert(starts==1);
    s.phase=RW_SCOUT; req(p,RW_ACCEPTED); assert(starts==1);
    s.phase=RW_WAIT; p.seq=5; req(p,RW_INVALID); p.seq=0;
    s.right_trigger=false; req(p,RW_NOT_READY); assert(starts==1);
    p.op=V_ROW_READY; starts=0;
    req(p,RW_ACCEPTED); s.phase=RW_SCOUT; req(p,RW_ACCEPTED); assert(starts==1);
    p.op=V_ROW_PLAN; p.seq=0xbeef0001; p.xyz[0]=800; p.xyz[1]=602; p.xyz[2]=198; p.age_ms=501;
    req(p,RW_STALE); p.age_ms=400; p.side=1; req(p,RW_INVALID);
    p.side=0; s.pose_valid=false; req(p,RW_NOT_READY); s.pose_valid=true;
    --p.xyz[2]; req(p,RW_INVALID); ++p.xyz[2];
    req(p,RW_ACCEPTED); p.age_ms=1000; req(p,RW_ACCEPTED);
    assert(plans==1 && w.active.observed_s==602); p.age_ms=400;
    s.target_id=p.seq; s.s_mm=666; s.phase=RW_APPROACH;
    row_wire_publish(&io,&s);
    assert(last.op==V_ROW_STATE && last.seq==2000 && last.xyz[0]==666 &&
           (uint16_t)last.claw[1]==0xbeef && last.claw[0]==1 && last.claw[2]==-1);
    ++p.seq; req(p,RW_BUSY); --p.seq;
    ++p.xyz[0]; ++p.xyz[2]; req(p,RW_INVALID);
    p.xyz[0]=p.xyz[1]=p.xyz[2]=0;
    p.op=V_ROW_PICK; p.claw[0]=2; p.claw[1]=1500;
    req(p,RW_NOT_READY); s.phase=RW_STATION; s.station_since=1700;
    req(p,RW_STALE); p.age_ms=200;
    p.side=1; req(p,RW_INVALID); assert(!picks && !w.active.mark);
    p.side=0; req(p,RW_ACCEPTED);
    s.phase=RW_PICKING; req(p,RW_ACCEPTED); assert(picks==1);
    ++p.claw[1]; req(p,RW_INVALID); --p.claw[1];
    row_wire_finish(&w,&io,s.target_id,RW_EMPTY); req(p,RW_EMPTY); assert(picks==1);
    p.op=V_ROW_QUERY; p.claw[0]=p.claw[1]=0; req(p,RW_EMPTY);
    s.phase=RW_SCOUT; p.op=V_ROW_PLAN; ++p.seq; p.xyz[0]=800; p.xyz[1]=802; p.xyz[2]=-2; req(p,RW_ACCEPTED);
    p.op=V_ROW_SKIP; p.xyz[0]=p.xyz[1]=p.xyz[2]=0; req(p,RW_SKIPPED); req(p,RW_SKIPPED); assert(skips==1);
    /* An evicted token cannot cause a second visit or a second motor command. */
    for (unsigned i=0;i<8;++i) {
        ++p.seq; p.op=V_ROW_PLAN; p.xyz[0]=800; p.xyz[1]=750; p.xyz[2]=50; req(p,RW_ACCEPTED);
        row_wire_finish(&w,&io,p.seq,RW_SKIPPED);
    }
    p.seq=0xbeef0001; req(p,RW_STALE);
    row_wire_begin(&w,++s.run_id); req(p,RW_STALE);
    p.job=s.run_id; p.op=V_ROW_PLAN; p.seq=1; s.phase=RW_SCOUT; req(p,RW_ACCEPTED);
    s.phase=RW_STATION; s.target_id=1;
    p.op=V_ROW_PICK; p.xyz[0]=p.xyz[1]=p.xyz[2]=0; p.claw[0]=3; p.claw[1]=1500;
    p.claw[2]=11000; req(p,RW_INVALID); p.claw[2]=0; req(p,RW_INVALID);
    p.claw[2]=5473; req(p,RW_ACCEPTED); req(p,RW_ACCEPTED); assert(picks==2);
    ++p.claw[2]; req(p,RW_INVALID); --p.claw[2];
    row_wire_finish(&w,&io,1,RW_SUCCESS); req(p,RW_SUCCESS); assert(picks==2);
    s.auto_pick_jog=true; s.right_trigger=true; s.direction=1; s.phase=RW_SCOUT;
    s.s_mm=70000; s.route_mm=80000; s.target_id=0;
    row_wire_begin(&w,++s.run_id);
    row_wire_publish(&io,&s);
    assert(last.op==V_ROW_JOG_STATE && last.xyz[0]==4464 && last.xyz[1]==1 &&
           last.claw[1]==14464 && last.claw[2]==1 && last.age_ms==3);
    p=(VisionPacket){.op=V_ROW_JOG_PLAN,.job=s.run_id,.seq=1,.xyz={4564,1,100}};
    req(p,RW_ACCEPTED); assert(w.active.stop==70100 && w.active.observed_s==70000);
    s.phase=RW_APPROACH; s.target_id=1; s.board_ms=3000;
    p=(VisionPacket){.op=V_ROW_RETARGET,.job=s.run_id,.seq=1,.xyz={4572,1,35},.claw={2900,0,0},.age_ms=100};
    req(p,RW_NOT_READY);
    s.servo_enabled=true; req(p,RW_ACCEPTED); req(p,RW_ACCEPTED); assert(retargets==1);
    ++p.xyz[2]; req(p,RW_INVALID); --p.xyz[2];
    p.xyz[2]=81; req(p,RW_INVALID); p.xyz[2]=35;
    --p.claw[0]; req(p,RW_STALE);
    ++p.claw[0]; ++p.xyz[0]; req(p,RW_INVALID);
    p=(VisionPacket){.op=V_ROW_FINE,.job=s.run_id,.seq=1,.xyz={4556,1,0},.claw={2990,0,0},.age_ms=10};
    req(p,RW_NOT_READY);
    s.phase=RW_STATION; s.target_id=1;
    s.station_since=2995; req(p,RW_STALE);
    s.board_ms=3200; p.claw[0]=3100; p.age_ms=100;
    req(p,RW_ACCEPTED); req(p,RW_ACCEPTED); assert(fines==1);
    s.board_ms=3500; s.station_since=3200;
    p=(VisionPacket){.op=V_ROW_PICK,.job=s.run_id,.seq=1,.claw={2,1500},.age_ms=100};
    req(p,RW_ACCEPTED); assert(picks==3);
    s.phase=RW_SCOUT; s.target_id=0; row_wire_begin(&w,++s.run_id);
    p=(VisionPacket){.op=V_ROW_JOG_PLAN,.job=s.run_id,.seq=1,.xyz={4564,1,100}};
    req(p,RW_ACCEPTED);
    s.phase=RW_APPROACH; s.target_id=1; s.board_ms=3900;
    p=(VisionPacket){.op=V_ROW_QUEUE_PICK,.job=s.run_id,.seq=1,.xyz={3850,0,0},.claw={2,1500},.age_ms=50};
    req(p,RW_ACCEPTED); req(p,RW_ACCEPTED);
    row_wire_station_pick(&w,&io,&s); assert(picks==3);
    --p.xyz[0]; req(p,RW_STALE);
    s.phase=RW_STATION; s.station_since=s.board_ms=4700;
    row_wire_station_pick(&w,&io,&s); row_wire_station_pick(&w,&io,&s);
    assert(picks==4 && last.claw[0]==V_ROW_PICK && last.claw[1]==4700 && last.xyz[0]==4700);
    puts("row wire: confirmed handoff, scoped replay protection, skip, empty and freshness passed");
    return 0;
}
