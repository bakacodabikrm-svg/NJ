#include "wire.h"
#include <string.h>
static uint16_t crc16(const uint8_t *p,unsigned n) {
    uint16_t crc=0xffff;
    while(n--) {
        crc^=(uint16_t)(*p++<<8);
        for(int i=0;i<8;i++) crc=(uint16_t)((crc&0x8000)?((unsigned)crc<<1)^0x1021:((unsigned)crc<<1));
    }
    return crc;
}
static void put16(uint8_t *p,uint16_t n){p[0]=(uint8_t)n;p[1]=(uint8_t)(n>>8);}
static uint16_t get16(const uint8_t *p){return (uint16_t)(p[0]|((uint16_t)p[1]<<8));}
static void put32(uint8_t *p,uint32_t n){put16(p,(uint16_t)n);put16(p+2,(uint16_t)(n>>16));}
static uint32_t get32(const uint8_t *p){return get16(p)|((uint32_t)get16(p+2)<<16);}
void wire_encode(uint8_t b[WIRE_SIZE],const VisionPacket *p){
    b[0]=0xa5;b[1]=0x5a;b[2]=WIRE_VERSION;b[3]=p->op;b[4]=p->side;b[5]=p->status;
    put32(b+6,p->job);put32(b+10,p->seq);
    for(int i=0;i<3;i++){
        put16(b+14+2*i,(uint16_t)p->xyz[i]);
        put16(b+20+2*i,(uint16_t)p->claw[i]);
    }
    put16(b+26,p->age_ms);put16(b+28,crc16(b+2,26));
}
bool wire_feed(VisionParser *v,uint8_t byte,VisionPacket *p){
    uint8_t *b=v->data;
    b[v->used++]=byte;
    for(;;){
        if(b[0]==0xa5 && (v->used==1 || b[1]==0x5a)){
            if(v->used<WIRE_SIZE)return false;
            const uint8_t op=b[3], status=b[5];
            bool original=op>=V_SCOUT && op<=V_PC_ACK &&
                (status<=(op==V_PC_ACK?V_PICK_OLD:V_IN_JAW) ||
                 (op==V_PC_PICK && status==V_MARK_LENGTH));
            bool station=((op==V_STOP_REQUEST || op==V_CANCEL_REQUEST || op==V_JOB_QUERY || op==V_BENCH_STOP) && status==0) ||
                (op==V_MOTION && status<=31) || (op==V_JOB_RESULT && status>=1 && status<=3);
            bool row=b[4]==0 && (((op==V_ROW_STATE || op==V_ROW_STATE_RIGHT_TRIGGER || op==V_ROW_JOG_STATE) && status<=7) ||
                (op>=V_ROW_READY && op<=V_ROW_QUERY && status==0) ||
                ((op==V_ROW_READY_RIGHT || op==V_ROW_OBSERVE_RIGHT || op==V_ROW_CLEAR_RIGHT || op==V_ROW_BRAKE_RIGHT ||
                  (op>=V_ROW_JOG_PLAN && op<=V_ROW_QUEUE_PICK)) && status==0) ||
                (op==V_ROW_RECEIPT && status>=1 && status<=10));
            if(b[2]==WIRE_VERSION && b[4]<2 && (original || station || row) && get16(b+28)==crc16(b+2,26)){
                p->op=b[3];p->side=b[4];p->status=b[5];
                p->job=get32(b+6);p->seq=get32(b+10);
                for(int i=0;i<3;i++){
                    p->xyz[i]=(int16_t)get16(b+14+2*i);
                    p->claw[i]=(int16_t)get16(b+20+2*i);
                }
                p->age_ms=get16(b+26);v->used=0;return true;
            }
        }
        if(--v->used==0)return false;
        memmove(b,b+1,v->used);
    }
}
