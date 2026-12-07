#include "x5_station.h"
#include <assert.h>
#include <stdio.h>

static VisionPacket replies[16];
static unsigned count,stops,starts,aborts;
static void send(const VisionPacket *p) {
    uint8_t bytes[WIRE_SIZE];
    wire_encode(bytes,p);
    VisionParser parser={0};
    for (unsigned i=0;i<WIRE_SIZE;i++) {
        bool ok=wire_feed(&parser,bytes[i],&replies[count]);
        assert(ok==(i==WIRE_SIZE-1));
    }
    ++count;
}
static void stop(void) { ++stops; }
static bool start(uint8_t mark,uint16_t length,uint32_t now) {
    (void)now;
    assert(mark==2 && length==1600);
    ++starts;
    return true;
}
static void abort_arm(void) { ++aborts; }
static const X5Callbacks io={send,stop,start,abort_arm};
static VisionPacket request(unsigned op,uint32_t job) {
    VisionPacket p={0};
    p.op=(uint8_t)op;
    p.job=p.seq=job;
    if (op==V_PC_PICK) { p.status=V_MARK_LENGTH; p.claw[0]=2; p.claw[1]=1600; }
    return p;
}
static void roundtrip(X5Station *s,VisionPacket req,X5Feedback *f,uint32_t now) {
    uint8_t b[WIRE_SIZE];
    wire_encode(b,&req);
    VisionParser parser={0};
    VisionPacket p;
    bool got=false;
    for(unsigned i=0;i<WIRE_SIZE;++i) got=wire_feed(&parser,b[i],&p);
    assert(got);
    count=0;
    x5_request(s,&io,&p,f,now);
}
static void test_bench(void) {
    X5Station s={0}; X5Feedback f={0}; X5GyroStill gyro={0};
    f.can_stop=f.can_bench=true;
    f.motion.status=4; /* IMU true, four-wheel valid absent. */
    unsigned before_stops=stops,before_starts=starts;
    assert(!x5_gyro_still(&gyro,true,true,1000));
    assert(!x5_gyro_still(&gyro,true,true,1000)); /* One frozen sample. */
    assert(!x5_gyro_still(&gyro,true,true,1099));
    assert(x5_gyro_still(&gyro,true,true,1100));
    assert(!x5_gyro_still(&gyro,false,true,1101));
    assert(!x5_gyro_still(&gyro,true,true,1305));
    assert(!x5_gyro_still(&gyro,true,false,1306)); /* Rate source changed. */
    assert(x5_gyro_still(&gyro,true,false,1406));
    assert(!x5_bench_arm(&s,10,false));
    roundtrip(&s,request(V_BENCH_STOP,1),&f,11); assert(!s.current.job && stops==before_stops);
    assert(x5_bench_arm(&s,12,true) && !x5_bench_arm(&s,13,true));
    roundtrip(&s,request(V_STOP_REQUEST,1),&f,14);
    assert(!s.current.job && x5_bench_locked(&s) && replies[0].status==20 && stops==before_stops);
    roundtrip(&s,request(V_BENCH_STOP,1),&f,15);
    assert(s.current.job==1 && s.current.bench && !s.bench_armed && replies[0].status==20 && stops==before_stops);
    roundtrip(&s,request(V_PC_PICK,1),&f,16); assert(starts==before_starts);
    f.settled=true; roundtrip(&s,request(V_JOB_QUERY,1),&f,116);
    assert(replies[0].status==21 && !(replies[0].status&2));
    roundtrip(&s,request(V_PC_PICK,1),&f,117);
    roundtrip(&s,request(V_PC_PICK,1),&f,120); assert(starts==before_starts+1);
    roundtrip(&s,request(V_BENCH_STOP,2),&f,130); assert(s.current.job==1);
    x5_station_tick(&s,&io,150,false,false); assert(!x5_bench_locked(&s));
    roundtrip(&s,request(V_BENCH_STOP,2),&f,155); assert(!s.current.job);
    assert(x5_bench_arm(&s,156,true));
    roundtrip(&s,request(V_BENCH_STOP,2),&f,157);
    roundtrip(&s,request(V_PC_PICK,2),&f,159);
    roundtrip(&s,request(V_CANCEL_REQUEST,2),&f,160); assert(aborts==1 && s.current.cancelled);
    roundtrip(&s,request(V_CANCEL_REQUEST,2),&f,161); assert(aborts==1);
    x5_station_tick(&s,&io,163,true,true); assert(x5_bench_locked(&s));
    x5_station_tick(&s,&io,180,false,true); assert(!x5_bench_locked(&s) && replies[count-1].status==3);
    assert(x5_bench_arm(&s,181,true));
    x5_station_abort(&s,&io); assert(!x5_bench_locked(&s));
    assert(x5_bench_arm(&s,182,true));
    x5_station_tick(&s,&io,90182,false,false); assert(!x5_bench_locked(&s));
    assert(x5_bench_arm(&s,90183,true));
    roundtrip(&s,request(V_BENCH_STOP,3),&f,180183); assert(!s.current.job && !x5_bench_locked(&s));
    assert(stops==before_stops);
}
int main(void) {
    X5Station s={0};
    X5Feedback f={0};
    f.can_stop=true; f.motion.status=6;
    VisionPacket pick=request(V_PC_PICK,957), halt=request(V_STOP_REQUEST,957);
    roundtrip(&s,pick,&f,0); assert(!starts && replies[0].status==V_PICK_NOT_READY);
    roundtrip(&s,halt,&f,1); assert(stops==1 && replies[0].status==6 && replies[0].job==957);
    roundtrip(&s,pick,&f,2); assert(!starts && replies[0].status==V_PICK_NOT_READY);
    roundtrip(&s,request(V_STOP_REQUEST,42),&f,3); assert(stops==1 && replies[0].job==957);
    f.settled=true;
    pick.age_ms=501;
    roundtrip(&s,pick,&f,550); assert(!starts && replies[0].status==V_PICK_OLD);
    pick.age_ms=10;
    pick.side=1; roundtrip(&s,pick,&f,552);
    assert(!starts && !s.current.submitted && replies[0].status==V_PICK_INVALID);
    pick.side=0;
    roundtrip(&s,pick,&f,555); assert(starts==1 && replies[0].status==V_PICK_STARTED);
    roundtrip(&s,pick,&f,567); assert(starts==1 && replies[0].status==V_PICK_STARTED);
    roundtrip(&s,request(V_CANCEL_REQUEST,957),&f,570); assert(replies[0].op==V_MOTION && replies[0].status==15);
    roundtrip(&s,request(V_JOB_QUERY,957),&f,580); assert(replies[0].status==15);
    x5_station_tick(&s,&io,600,true,false); assert(s.current.job==957);
    x5_station_tick(&s,&io,620,false,false); assert(!s.current.job && replies[count-1].status==1);
    roundtrip(&s,pick,&f,660); assert(starts==1 && count==2 && replies[1].op==V_JOB_RESULT);
    pick.claw[1]=1300;
    roundtrip(&s,pick,&f,690); assert(count==1 && replies[0].status==V_PICK_INVALID);
    roundtrip(&s,request(V_JOB_QUERY,957),&f,730); assert(count==1 && replies[0].status==1);
    roundtrip(&s,request(V_STOP_REQUEST,42),&f,800); assert(stops==2 && replies[0].status==6);
    roundtrip(&s,request(V_CANCEL_REQUEST,42),&f,900); assert(!s.current.job && replies[0].status==3);
    roundtrip(&s,request(V_STOP_REQUEST,16),&f,0xfffffff0);
    x5_station_tick(&s,&io,8010,false,false); assert(!s.current.job && replies[count-1].status==3);
    test_bench();
    puts("X5 normal and single-use bench: gyro sample span, distinct stop ops, flags, lease, cancel, retry and wraparound passed");
    return 0;
}
