#include "x5_station.h"
#include <string.h>

enum { COMPLETE=1, FAILED=2, CANCELLED=3, STOP_LEASE_MS=8000, TARGET_FRESH_MS=500, BENCH_ARM_MS=90000 };

bool x5_bench_arm(X5Station *s,uint32_t now,bool eligible) {
    if (!eligible || s->bench_armed || s->current.job) return false;
    s->bench_armed=true; s->bench_arm_ms=now; return true;
}
bool x5_bench_locked(const X5Station *s) { return s->bench_armed || s->current.bench; }
bool x5_gyro_still(X5GyroStill *s,bool quiet,bool direct,uint32_t sample_ms) {
    if (!quiet) { s->tracking=false; return false; }
    if (!s->tracking || s->direct!=direct || sample_ms-s->last>200u) {
        s->since=sample_ms; s->direct=direct; s->tracking=true;
    }
    s->last=sample_ms;
    return sample_ms-s->since>=100u;
}

static void result(const X5Callbacks *io,const X5Job *j) {
    VisionPacket p={0};
    p.op=V_JOB_RESULT;
    p.job=p.seq=j->job;
    p.status=j->result;
    io->send(&p);
}
static void finish(X5Station *s,const X5Callbacks *io,unsigned status) {
    s->current.result=(uint8_t)status;
    s->history[s->history_next]=s->current;
    s->history_next=(uint8_t)((s->history_next+1u)%8u);
    result(io,&s->current);
    memset(&s->current,0,sizeof s->current);
}
void x5_bench_cancel(X5Station *s,const X5Callbacks *io) {
    s->bench_armed=false;
    if (!s->current.bench) return;
    if (!s->current.submitted) { finish(s,io,CANCELLED); return; }
    if (!s->current.cancelled && io->abort_arm) {
        s->current.cancelled=true;
        io->abort_arm();
    }
}
static void ack(const X5Callbacks *io,const VisionPacket *request,uint8_t status) {
    VisionPacket p=*request;
    p.op=V_PC_ACK;
    p.status=status;
    io->send(&p);
}
VisionPacket x5_motion(const X5Station *s,const X5Feedback *feedback) {
    VisionPacket p=feedback->motion;
    p.op=V_MOTION;
    p.job=s->current.job;
    if (p.job && feedback->settled) p.status|=1u;
    if (s->current.submitted) p.status|=8u;
    if (x5_bench_locked(s)) p.status|=16u;
    return p;
}
static void send_motion(const X5Station *s,const X5Callbacks *io,const X5Feedback *feedback) {
    VisionPacket m=x5_motion(s,feedback);
    io->send(&m);
}
static bool same_target(const X5Job *j,const VisionPacket *p) {
    return j->submitted && p->claw[0]==j->mark && p->claw[1]==j->extension;
}
void x5_request(X5Station *s,const X5Callbacks *io,const VisionPacket *p,
                const X5Feedback *f,uint32_t now) {
    if (s->bench_armed && now-s->bench_arm_ms>=BENCH_ARM_MS) s->bench_armed=false;
    if (p->op!=V_PC_PICK && p->op!=V_STOP_REQUEST && p->op!=V_BENCH_STOP && p->op!=V_CANCEL_REQUEST && p->op!=V_JOB_QUERY)
        return;
    if (p->side || !p->job || p->job!=p->seq || p->xyz[0] || p->xyz[1] || p->xyz[2] || p->claw[2] ||
        (p->op==V_PC_PICK ? (p->status!=V_MARK_LENGTH || p->claw[0]<1 || p->claw[0]>2 ||
                              p->claw[1]<0 || p->claw[1]>2000) : (p->status || p->claw[0] || p->claw[1]))) {
        if (p->op==V_PC_PICK) ack(io,p,V_PICK_INVALID);
        return;
    }
    for (unsigned i=0;i<8u;++i) {
        const X5Job *old=&s->history[i];
        if (old->job!=p->job) continue;
        if (p->op==V_PC_PICK) {
            if (!same_target(old,p)) { ack(io,p,V_PICK_INVALID); return; }
            ack(io,p,V_PICK_STARTED);
        }
        result(io,old);
        return;
    }
    if (p->op==V_STOP_REQUEST || p->op==V_BENCH_STOP) {
        bool bench=p->op==V_BENCH_STOP;
        bool eligible=bench ? (s->bench_armed && f->can_bench) : (!s->bench_armed && f->can_stop);
        if (!s->current.job && eligible && p->age_ms<=TARGET_FRESH_MS) {
            s->current.job=p->job;
            s->opened_ms=now;
            s->current.bench=bench;
            if (bench) s->bench_armed=false; else io->stop_base();
            /* The input feedback snapshot predates this new stop. */
            X5Feedback braking=*f;
            braking.settled=false;
            send_motion(s,io,&braking);
        } else send_motion(s,io,f);
        return;
    }
    if (p->op==V_JOB_QUERY) { send_motion(s,io,f); return; }
    if (p->op==V_CANCEL_REQUEST) {
        if (p->job==s->current.job && s->current.bench && s->current.submitted) {
            x5_bench_cancel(s,io); send_motion(s,io,f);
        } else if (p->job==s->current.job && !s->current.submitted) finish(s,io,CANCELLED);
        else send_motion(s,io,f);
        return;
    }
    if (p->job!=s->current.job) { ack(io,p,s->current.job?V_PICK_BUSY:V_PICK_NOT_READY); return; }
    if (s->current.submitted) { ack(io,p,same_target(&s->current,p)?V_PICK_STARTED:V_PICK_INVALID); return; }
    if (p->age_ms>TARGET_FRESH_MS || now-s->opened_ms>=STOP_LEASE_MS) { ack(io,p,V_PICK_OLD); return; }
    if (!f->settled || !io->start_arm((uint8_t)p->claw[0],(uint16_t)p->claw[1],now)) {
        ack(io,p,V_PICK_NOT_READY);
        return;
    }
    s->current.submitted=true;
    s->current.mark=(uint8_t)p->claw[0];
    s->current.extension=(uint16_t)p->claw[1];
    ack(io,p,V_PICK_STARTED);
}
void x5_station_tick(X5Station *s,const X5Callbacks *io,uint32_t now,bool busy,bool fault) {
    if (s->bench_armed && (fault || now-s->bench_arm_ms>=BENCH_ARM_MS)) s->bench_armed=false;
    if (!s->current.job) return;
    if (s->current.submitted) {
        if (!busy) finish(s,io,s->current.cancelled ? CANCELLED : fault ? FAILED : COMPLETE);
    } else if (fault || now-s->opened_ms>=STOP_LEASE_MS) finish(s,io,fault?FAILED:CANCELLED);
}
void x5_station_abort(X5Station *s,const X5Callbacks *io) {
    s->bench_armed=false;
    if (s->current.job && !s->current.submitted) finish(s,io,CANCELLED);
}
