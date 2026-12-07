#include "row_wire.h"
#include <string.h>

static void split_mm(int16_t fields[2],uint32_t n) {
    fields[0]=(int16_t)n;
    fields[1]=(int16_t)(n>>16);
}
static int32_t jog_plan_stop(const VisionPacket *p) {
    return (int32_t)((uint16_t)p->xyz[0]|((uint32_t)(uint16_t)p->xyz[1]<<16));
}

void row_wire_begin(RowWire *wire,uint32_t run) {
    memset(wire,0,sizeof *wire);
    wire->run_id=run;
}
void row_wire_publish(const RowWireIO *io,const RowSnapshot *s) {
    VisionPacket p={0};
    p.status=s->phase; p.job=s->run_id; p.seq=s->board_ms;
    if (s->auto_pick_jog) {
        p.op=V_ROW_JOG_STATE;
        split_mm(p.xyz,(uint32_t)s->s_mm);
        p.xyz[2]=s->v_mm_s;
        p.claw[0]=s->yaw10;
        /* The slot carries the route length when no target is active. */
        split_mm(p.claw+1,s->target_id ? s->target_id : (uint32_t)s->route_mm);
        p.age_ms=(s->pose_valid ? 1u : 0u)|(s->direction>0 ? 2u : 0u)|(s->target_id ? 4u : 0u);
    } else {
        p.op=s->right_trigger ? V_ROW_STATE_RIGHT_TRIGGER : V_ROW_STATE;
        p.xyz[0]=(int16_t)s->s_mm; p.xyz[1]=s->v_mm_s; p.xyz[2]=s->yaw10;
        split_mm(p.claw,s->target_id);
        p.claw[2]=s->direction;
        p.age_ms=s->pose_valid ? 0u : 65535u;
    }
    io->send(&p);
}
static void receipt(const RowWireIO *io,uint32_t run,uint32_t target,uint8_t op,RowReply status) {
    VisionPacket r={0};
    r.op=V_ROW_RECEIPT; r.status=(uint8_t)status;
    r.job=run; r.seq=target; r.claw[0]=op; io->send(&r);
}
static void pick_started(const RowWireIO *io,const RowSnapshot *s,int16_t extension) {
    VisionPacket r={0};
    r.op=V_ROW_RECEIPT; r.status=RW_ACCEPTED; r.job=s->run_id; r.seq=s->target_id;
    r.claw[0]=V_ROW_PICK;
    split_mm(r.claw+1,s->board_ms);
    split_mm(r.xyz,s->station_since);
    r.xyz[2]=extension;
    io->send(&r);
}
void row_wire_station_pick(RowWire *w,const RowWireIO *io,const RowSnapshot *s) {
    RowTarget *a=&w->active;
    if (s->phase!=RW_STATION || !s->pose_valid || a->id!=s->target_id ||
        w->run_id!=s->run_id || !a->queued_mark || a->mark) return;
    if (!io->pick(a->queued_mark,a->queued_extension,a->queued_lift_deg,s->board_ms)) return;
    a->mark=a->queued_mark; a->extension=(int16_t)a->queued_extension; a->lift_deg=(int16_t)a->queued_lift_deg;
    pick_started(io,s,a->extension);
}
void row_wire_finish(RowWire *w,const RowWireIO *io,uint32_t id,RowReply result) {
    if (!id || w->active.id!=id || result<RW_SUCCESS || result>RW_HARD_FAULT) return;
    w->active.result=(uint8_t)result;
    w->finished[w->next]=w->active;
    w->next=(uint8_t)((w->next+1u)%8u);
    memset(&w->active,0,sizeof w->active);
    receipt(io,w->run_id,id,V_ROW_QUERY,result);
}
static bool valid_fields(const VisionPacket *p) {
    bool pick=p->op==V_ROW_PICK || p->op==V_ROW_QUEUE_PICK;
    if (p->side || p->status || !p->job || (!pick && p->claw[2])) return false;
    if ((p->op==V_ROW_READY || p->op==V_ROW_READY_RIGHT)!=(p->seq==0)) return false;
    if (p->op==V_ROW_RETARGET || p->op==V_ROW_FINE)
        return jog_plan_stop(p)>=0 &&
               (p->op==V_ROW_RETARGET ? p->xyz[2]>=0 && p->xyz[2]<=80 : !p->xyz[2]);
    if (p->op==V_ROW_PLAN) {
        if (p->xyz[0]<0 || p->xyz[0]>2200 || p->xyz[0]-p->xyz[1]!=p->xyz[2]) return false;
    } else if (p->op==V_ROW_JOG_PLAN) {
        int32_t stop=jog_plan_stop(p);
        int64_t observed=(int64_t)stop-p->xyz[2];
        if (stop<0 || observed<INT32_MIN || observed>INT32_MAX) return false;
    } else if (p->xyz[2] || (p->op!=V_ROW_QUEUE_PICK && (p->xyz[0] || p->xyz[1]))) return false;
    if (pick) {
        if (p->claw[1]<0 || p->claw[1]>2000) return false;
        if (p->claw[0]==3) return p->claw[2]>1000 && p->claw[2]<11000;
        return (p->claw[0]==1 || p->claw[0]==2) && p->claw[2]==0;
    }
    return !p->claw[0] && !p->claw[1];
}
static bool conflicting(const RowTarget *target,const VisionPacket *p,bool plan,int32_t stop) {
    return (plan && target->stop!=stop) ||
        (p->op==V_ROW_PICK && target->mark &&
         (target->mark!=p->claw[0] || target->extension!=p->claw[1] || target->lift_deg!=p->claw[2]));
}
static RowReply servo_request(RowTarget *a,const RowWireIO *io,const RowSnapshot *s,const VisionPacket *p) {
    if (!s->servo_enabled || !s->pose_valid || s->target_id!=p->seq || a->id!=p->seq || a->mark)
        return RW_NOT_READY;
    uint32_t frame=(uint16_t)p->claw[0]|((uint32_t)(uint16_t)p->claw[1]<<16);
    int32_t stop=jog_plan_stop(p);
    uint8_t lean=(uint8_t)p->xyz[2];
    if (stop>s->route_mm) return RW_INVALID;
    if (a->servo_op && frame==a->servo_frame)
        return p->op==a->servo_op && stop==a->servo_stop && lean==a->servo_lean ? RW_ACCEPTED : RW_INVALID;
    unsigned max_age=p->op==V_ROW_FINE ? 400u : 250u;
    if (!frame || p->age_ms>max_age || s->board_ms-frame>max_age ||
        (a->servo_op && (int32_t)(frame-a->servo_frame)<=0)) return RW_STALE;
    if (p->op==V_ROW_FINE) {
        if (s->phase!=RW_STATION || !io->fine) return RW_NOT_READY;
        if ((int32_t)(frame-s->station_since)<=0 || p->age_ms>=s->board_ms-s->station_since)
            return RW_STALE;
        if (!io->fine(stop)) return RW_NOT_READY;
    } else {
        if (s->phase!=RW_APPROACH || !io->retarget || !io->retarget(stop,lean)) return RW_NOT_READY;
    }
    a->servo_frame=frame; a->servo_stop=stop; a->servo_op=p->op; a->servo_lean=lean;
    return RW_ACCEPTED;
}
static RowReply request(RowWire *w,const RowWireIO *io,const RowSnapshot *s,const VisionPacket *p) {
    if (!valid_fields(p)) return RW_INVALID;
    if (p->job!=w->run_id || p->job!=s->run_id) return RW_STALE;
    if (p->op==V_ROW_QUEUE_PICK) {
        RowTarget *a=&w->active;
        if (!s->servo_enabled || s->target_id!=p->seq || a->id!=p->seq || !s->pose_valid ||
            (s->phase!=RW_APPROACH && s->phase!=RW_STATION)) return RW_NOT_READY;
        uint32_t frame=(uint16_t)p->xyz[0]|((uint32_t)(uint16_t)p->xyz[1]<<16);
        if (a->queued_mark && frame==a->pick_frame)
            return a->queued_mark==p->claw[0] && a->queued_extension==p->claw[1] &&
                   a->queued_lift_deg==p->claw[2] ? RW_ACCEPTED : RW_INVALID;
        if (!frame || p->age_ms>500u || s->board_ms-frame>500u ||
            (a->queued_mark && (int32_t)(frame-a->pick_frame)<=0)) return RW_STALE;
        a->pick_frame=frame;
        a->queued_mark=(uint8_t)p->claw[0]; a->queued_extension=(uint16_t)p->claw[1];
        a->queued_lift_deg=(uint16_t)p->claw[2];
        return RW_ACCEPTED;
    }
    if (p->op==V_ROW_RETARGET || p->op==V_ROW_FINE)
        return servo_request(&w->active,io,s,p);
    bool plan=p->op==V_ROW_PLAN || p->op==V_ROW_JOG_PLAN;
    int32_t stop=p->op==V_ROW_JOG_PLAN ? jog_plan_stop(p) : p->xyz[0];
    if (plan && ((p->op==V_ROW_JOG_PLAN)!=s->auto_pick_jog || (s->auto_pick_jog && stop>s->route_mm)))
        return RW_INVALID;
    if (p->op==V_ROW_READY || p->op==V_ROW_READY_RIGHT) {
        if ((p->op==V_ROW_READY_RIGHT)!=s->right_trigger) return RW_NOT_READY;
        if (s->phase==RW_WAIT) return io->ready() ? RW_ACCEPTED : RW_NOT_READY;
        return (s->phase>=RW_SCOUT && s->phase<=RW_PICKING) ? RW_ACCEPTED : RW_NOT_READY;
    }
    for (unsigned i=0;i<8;++i) {
        const RowTarget *old=&w->finished[i];
        if (old->id==p->seq) return conflicting(old,p,plan,stop) ? RW_INVALID : (RowReply)old->result;
    }
    RowTarget *a=&w->active;
    if (a->id!=p->seq) {
        if (p->seq<=w->high_water) return RW_STALE;
        if (p->op==V_ROW_QUERY) return RW_UNKNOWN;
        if (!plan) return RW_NOT_READY;
        if (a->id) return RW_BUSY;
        if (p->age_ms>500u) return RW_STALE;
        if (s->phase!=RW_SCOUT || !s->pose_valid || !io->plan(p->seq,stop)) return RW_NOT_READY;
        w->high_water=a->id=p->seq; a->stop=stop;
        a->observed_s=p->op==V_ROW_JOG_PLAN ? stop-p->xyz[2] : p->xyz[1];
        return RW_ACCEPTED;
    }
    if (conflicting(a,p,plan,stop)) return RW_INVALID;
    if (plan || p->op==V_ROW_QUERY) return RW_ACCEPTED;
    if (p->op==V_ROW_SKIP) {
        if (a->mark || !io->skip()) return RW_NOT_READY;
        row_wire_finish(w,io,p->seq,RW_SKIPPED);
        return RW_SKIPPED;
    }
    if (a->mark) return RW_ACCEPTED; /* Duplicate already-submitted identical pick. */
    if (s->phase!=RW_STATION || !s->pose_valid || s->target_id!=p->seq) return RW_NOT_READY;
    if (p->age_ms>500u || p->age_ms>=s->board_ms-s->station_since) return RW_STALE;
    if (!io->pick((uint8_t)p->claw[0],(uint16_t)p->claw[1],(uint16_t)p->claw[2],s->board_ms)) return RW_NOT_READY;
    a->mark=(uint8_t)p->claw[0]; a->extension=p->claw[1]; a->lift_deg=p->claw[2]; return RW_ACCEPTED;
}
bool row_wire_request(RowWire *w,const RowWireIO *io,const RowSnapshot *s,const VisionPacket *p) {
    if ((p->op<V_ROW_READY || p->op>V_ROW_QUERY) && p->op!=V_ROW_READY_RIGHT &&
        (p->op<V_ROW_JOG_PLAN || p->op>V_ROW_FINE) && p->op!=V_ROW_QUEUE_PICK) return false;
    RowReply result=request(w,io,s,p);
    if (p->op==V_ROW_PICK && result==RW_ACCEPTED && s->phase==RW_STATION && s->target_id==p->seq)
        pick_started(io,s,w->active.extension);
    else
        receipt(io,p->job,p->seq,p->op,result);
    return true;
}
