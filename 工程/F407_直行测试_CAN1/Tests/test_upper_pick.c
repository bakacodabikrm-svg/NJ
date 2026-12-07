/* Native frame-level simulator. Run Tests/run.py upper. */
#include <assert.h>
#include <stdio.h>
#define UPPER_PICK_HOST_TEST
#include "upper_pick.c"

typedef struct {
    int32_t q, from, target;
    uint32_t start;
    unsigned scale, ma, open_count, close_count, rail_count, stops;
    bool moving, torque;
} Sim;
static Sim drives[AXES];
/* Physical drives connected to the test bus, independent of firmware routing. */
static const uint8_t installed_id[AXES] = { [LIFT]=1, [SLIDE]=3, [JAW]=5 };
static UpperFrame queue[32];
static unsigned head,tail,count_in,preflight_step,stop_requests;
static uint8_t input[24],op_in;
static uint32_t clock_ms;
static bool drop_move_reply,empty_grip,skip_slide,drop_stop,wrong_home,bad_voltage,edge_grip;
static int32_t expected_height,expected_stroke,expected_pre;
static unsigned pull_count,return_count,pre_count;
static bool dropped;
static uint32_t sim_tsr, sim_esr, injected_esr;
static unsigned injected_status,tx_count;
static bool only_stow_reads;
static unsigned axis_from_id(uint32_t id) {
    unsigned a;
    for (a=0;a<AXES;++a) if (id>>8==installed_id[a]) return a;
    assert(0); return 0;
}
bool upper_test_bus_init(void) { return true; }
uint32_t tx_status(void) { return sim_tsr; }
uint32_t bus_error(void) { return sim_esr; }
void mark_lec(void) { sim_esr=(sim_esr&~0x70u)|0x70u; }
bool upper_test_tx_ready(unsigned count) { assert(count>=1 && count<=3); return !(sim_esr&4u); }
void upper_test_cancel_tx(void) { count_in=0; }
int upper_test_rx(UpperFrame *f) {
    if (head==tail) return 0;
    *f=queue[tail++%32]; return 1;
}
static void reply(unsigned a,uint8_t op,uint8_t *b,unsigned len) {
    b[len++]=CHECK;
    for (unsigned i=0;i<len;i+=7) {
        assert(head-tail<32);
        UpperFrame *f=&queue[head++%32];
        f->id=((uint32_t)installed_id[a]<<8)|(i/7);
        unsigned n=len-i; if (n>7) n=7;
        f->len=(uint8_t)(n+1); f->bytes[0]=op;
        memcpy(f->bytes+1,b+i,n);
    }
}
static void sign_bytes(uint8_t *b,int32_t value,unsigned n) {
    b[0]=(uint8_t)(value<0);
    uint32_t v=(uint32_t)magnitude(value);
    if (n==2) put16(b+1,(uint16_t)v); else put32(b+1,v);
}
static void motion(unsigned a,uint8_t op,uint8_t *arg) {
    Sim *s=&drives[a];
    assert(arg[0]<=1 && !s->moving);
    if (op==0xc5) {
        assert(a==JAW && s->q==-35000 && drives[LIFT].q==expected_height &&
               drives[SLIDE].q==expected_stroke);
        assert(!memcmp(arg,"\x00\x05\xdc\x05\xdc\x00\x75\x30",8));
        s->torque=true; s->q=empty_grip ? 0 : -14600; s->ma=empty_grip ? 1250 : 1480; ++s->close_count;
        return;
    }
    unsigned angle_offset=op==0xcb ? 3 : 7;
    int32_t delta=(int32_t)(uint_be(arg+angle_offset,4)*10/s->scale);
    if (arg[0]) delta=-delta;
    s->target=s->q+delta; s->from=s->q; s->start=clock_ms; s->moving=true;
    if (op==0xcb) {
        assert(a==JAW && arg[0]==1 && uint_be(arg+1,2)==30000 && arg[7]==2 && !arg[8]);
        assert(uint_be(arg+9,2)==2000 && s->target==-35000);
        assert(!s->torque);
        if (p.phase==OPEN) {
            assert(drives[SLIDE].q==expected_pre && drives[LIFT].q==expected_height);
        } else if (p.row_pick && p.empty) {
            assert(p.phase==RELEASE && drives[SLIDE].q==expected_stroke);
        } else assert(!drives[SLIDE].q);
        ++s->open_count;
    } else {
        assert(op==0xcd && a!=JAW && arg[11]==2 && !arg[12]);
        ++s->rail_count;
        if (a==LIFT) {
            unsigned short_move=expected_height==10000 && s->target==expected_height;
            assert(uint_be(arg+1,2)==(short_move ? 500u : 3500u));
            assert(uint_be(arg+3,2)==(short_move ? 500u : 2500u));
            assert(uint_be(arg+5,2)==(short_move ? 3000u : 18000u) && uint_be(arg+13,2)==3000);
            if (s->target!=expected_height) {
                assert(s->target==expected_height+50000 && drives[JAW].torque && !empty_grip); ++pull_count;
            }
        } else {
            assert(uint_be(arg+1,2)==4500 && uint_be(arg+3,2)==4000 &&
                   uint_be(arg+5,2)==21000 && uint_be(arg+13,2)==1000);
            if (s->target==0) {
                if (p.phase==EMPTY_RETRACT)
                    assert(!drives[JAW].torque && drives[JAW].q==-35000 && drives[LIFT].q==expected_height);
                else assert(drives[JAW].torque && drives[LIFT].q==expected_height+50000);
                ++return_count;
            } else if (p.phase==APPROACH) {
                assert(s->target==expected_pre && expected_pre>0 && drives[LIFT].moving); ++pre_count;
            } else assert(s->target==expected_stroke && drives[JAW].q==-35000 && drives[LIFT].q==expected_height);
        }
    }
}
int upper_test_tx(UpperFrame *f) {
    unsigned a=axis_from_id(f->id);
    uint8_t op=f->bytes[0],b[20]={0}; unsigned n=0;
    if (only_stow_reads) {
        assert(a==SLIDE && f->len==2 && f->bytes[1]==CHECK);
        assert(tx_count<sizeof stow_queries && op==stow_queries[tx_count]);
    }
    Sim *s=&drives[a];
    assert(op!=0x16 && op!=0x68); /* Every path leaves drive communication settings alone. */
    ++tx_count;
    /* Complete immediately in mailbox 0; multi-fragment requests reuse it. */
    sim_tsr=(sim_tsr&~15u)|(injected_status ? injected_status : 3u);
    if (injected_status) { sim_esr=injected_esr; return 1; }
    if (!(f->id&255)) { count_in=0; op_in=op; }
    assert((f->id&255)==count_in/7 && op_in==op);
    memcpy(input+count_in,f->bytes+1,f->len-1); count_in+=f->len-1;
    unsigned expected=op==0xcd ? 16 : op==0xcb ? 12 : op==0xc5 ? 9 :
                      op==0xfe ? 3 : op==0xf3 ? 4 : 1;
    if (count_in<expected) return 1;
    assert(count_in==expected && input[expected-1]==CHECK);
    if (skip_slide && a==SLIDE) return 1;
    switch (op) {
    case 0x1a: b[0]=(uint8_t)(s->scale==100 ? 132 : 4); n=1; break;
    case 0x22: b[0]=2; b[1]=(uint8_t)(a!=JAW); b[14]=(uint8_t)!wrong_home; n=15; ++preflight_step; break;
    case 0x36: case 0x33: sign_bytes(b,op==0x36?s->q:s->target,4); n=5; break;
    case 0x35: sign_bytes(b,s->moving ? (s->target>s->q ? 100 : -100) : 0,2); n=3; break;
    case 0x27: put16(b,(uint16_t)s->ma); n=2; break;
    case 0x24: put16(b,bad_voltage ? 31000 : 15000); n=2; break;
    case 0x3b: b[0]=3; n=1; break;
    case 0x3a: b[0]=(uint8_t)(s->moving ? 129 : 131); n=1; break;
    case 0xc5: case 0xcb: case 0xcd:
        motion(a,op,input);
        if (drop_move_reply && !dropped) { dropped=true; return 1; }
        b[0]=2; n=1; break;
    case 0xfe: case 0xf3:
        ++s->stops; ++stop_requests;
        s->torque=s->moving=false; s->ma=0; s->target=s->q;
        if (drop_stop && a==LIFT) return 1;
        b[0]=2; n=1; break;
    default: assert(0);
    }
    reply(a,op,b,n); return 1;
}
static void reset(void) {
    memset(&p,0,sizeof p); memset(drives,0,sizeof drives);
    head=tail=count_in=preflight_step=stop_requests=pull_count=return_count=pre_count=clock_ms=0;
    dropped=drop_move_reply=empty_grip=skip_slide=drop_stop=wrong_home=bad_voltage=edge_grip=false;
    expected_pre=0;
    only_stow_reads=false;
    sim_tsr=7u<<26; sim_esr=injected_esr=injected_status=tx_count=0;
    drives[LIFT].scale=10; drives[SLIDE].scale=drives[JAW].scale=100;
    assert(upper_pick_init());
    assert(tx_count==0);
}
static void start_pick(unsigned mark,unsigned length) {
    expected_height=mark==1 ? 10000 : 110000; expected_stroke=(int32_t)length*61;
    assert(upper_pick_start((uint8_t)mark,(uint16_t)length,clock_ms));
    assert(!upper_pick_start((uint8_t)mark,(uint16_t)length,clock_ms));
}
static void tick(bool stopped) {
    ++clock_ms;
    if (edge_grip && p.phase==PULL && clock_ms-p.since>=25) drives[JAW].q=-12700;
    for (unsigned a=0;a<AXES;++a) {
        Sim *s=&drives[a];
        if (s->moving) {
            unsigned elapsed=clock_ms-s->start;
            if (elapsed>=55) { s->q=s->target; s->moving=false; s->ma=0; }
            else { s->q=s->from+(s->target-s->from)*(int32_t)elapsed/55; s->ma=200; }
        }
    }
    upper_pick_step(clock_ms,stopped);
}
static void finish(void) {
    for (unsigned i=0;i<5000 && upper_pick_busy();++i) tick(true);
}
static void successful(unsigned mark,unsigned length) {
    reset(); start_pick(mark,length); finish();
    assert(!upper_pick_busy() && !upper_pick_fault() && !strcmp(upper_pick_phase(),"DONE"));
    assert(preflight_step==3 && pull_count==1 && return_count==(length>0));
    assert(drives[JAW].open_count==2 && drives[JAW].close_count==1 && !drives[JAW].torque);
    assert(drives[SLIDE].q==0 && drives[JAW].q==-35000);
}
static void retry_stow_after_link_fault(bool no_ack) {
    reset(); only_stow_reads=true;
    injected_status=no_ack ? 9u : 3u; injected_esr=no_ack ? 0x80030u : 0u;
    assert(upper_pick_check_stowed(clock_ms)); finish();
    assert(upper_pick_fault() && !upper_pick_stowed() && !p.touched && tx_count==1);
    assert(!strcmp(upper_pick_phase(),no_ack ? "CAN2_NO_ACK" : "CAN2_TIMEOUT"));
    upper_pick_abort(); /* course finish(false) aborts after surfacing the original fault. */
    injected_status=injected_esr=0;
    for (unsigned i=0;i<200;++i) tick(true);
    assert(tx_count==1 && !upper_pick_check_stowed(clock_ms));
    assert(upper_pick_rearm_stow() && tx_count==1 && !upper_pick_fault());
    assert(!upper_pick_start_row(1,1000,clock_ms) && !upper_pick_stowed());

    /* An intact bus with the slide still outside the inner limit is insufficient. */
    tx_count=0; drives[SLIDE].q=drives[SLIDE].target=100;
    assert(upper_pick_check_stowed(clock_ms)); finish();
    assert(tx_count==5 && !upper_pick_stowed() && !upper_pick_start_row(1,1000,clock_ms));

    tx_count=0; drives[SLIDE].q=drives[SLIDE].target=0;
    assert(upper_pick_check_stowed(clock_ms)); tick(true);
    assert(!upper_pick_rearm_stow() && !upper_pick_start_row(1,1000,clock_ms));
    finish();
    assert(tx_count==5 && !stop_requests && !p.touched && upper_pick_stowed());
    assert(upper_pick_start_row(1,1000,clock_ms));
}
int main(void) {
    char inspect[225];
    reset(); expected_height=54730; expected_stroke=122000;
    assert(!upper_pick_start_row_at(3,2000,1000,clock_ms));
    assert(upper_pick_start_row_at(3,2000,5473,clock_ms));
    unsigned acknowledged=0;
    while (clock_ms<5000 && upper_pick_busy()) {
        tick(true);
        if (upper_pick_take_step(inspect,sizeof inspect,812,7)) {
            if (strstr(inspect,"ARMSTEP run=812 token=7 ")) {
                assert(strstr(inspect," args=")); ++acknowledged;
            } else assert(strstr(inspect,"ARMEND run=812 token=7 ") && strstr(inspect,"state=done"));
        }
    }
    assert(!upper_pick_fault() && upper_pick_stowed() && acknowledged>=5);
    retry_stow_after_link_fault(true);
    retry_stow_after_link_fault(false);
    reset(); only_stow_reads=true;
    assert(upper_pick_inspect_stow(0) && !upper_pick_inspect_stow(0));
    finish(); upper_pick_stow_report(inspect,sizeof inspect);
    assert(strstr(inspect,"q10=0 target10=0 rpm10=0 3A=83 3B=03") && strstr(inspect,"result=STOWED"));
    assert(!upper_pick_fault() && !upper_pick_stowed() && tx_count==5);
    reset(); only_stow_reads=true; drives[SLIDE].q=-60;
    p.fault=true; p.phase=FAILED; p.error="PRIOR_FAULT"; p.touched=true;
    assert(upper_pick_inspect_stow(0)); finish(); upper_pick_stow_report(inspect,sizeof inspect);
    assert(strstr(inspect,"q10=-60") && strstr(inspect,"NOT_STOWED ANGLE"));
    assert(upper_pick_fault() && !strcmp(upper_pick_phase(),"PRIOR_FAULT") && !stop_requests && tx_count==5);
    reset(); only_stow_reads=true; injected_status=9; injected_esr=0x80030u;
    assert(upper_pick_inspect_stow(0)); finish(); upper_pick_stow_report(inspect,sizeof inspect);
    assert(strstr(inspect,"q10=NA") && strstr(inspect,"op=36 result=CAN2_NO_ACK"));
    assert(!upper_pick_fault() && !stop_requests && tx_count==1);
    reset(); only_stow_reads=true;
    assert(upper_pick_inspect_stow(0)); tick(true); upper_pick_abort(); tick(true);
    upper_pick_stow_report(inspect,sizeof inspect);
    assert(strstr(inspect,"CANCELLED") && !upper_pick_fault() && !stop_requests && tx_count==1);
    successful(1,2000); successful(2,1234); successful(2,0);
    /* Partly open, far fruit: preextend together, finish opening at height before final 40+ mm. */
    reset(); drives[JAW].q=drives[JAW].target=-12000; expected_pre=61000; edge_grip=true;
    start_pick(2,1500); finish(); assert(!upper_pick_fault() && !upper_pick_busy() && pre_count==1);
    assert(p.contact_q==-12700 && pull_count==1 && return_count==1);
    /* Already open, shorter target: reserve exactly 40 mm. */
    reset(); drives[JAW].q=drives[JAW].target=-35000; expected_pre=18300;
    start_pick(2,700); finish(); assert(!upper_pick_fault() && pre_count==1 && drives[JAW].open_count==1);
    /* At fruit height, bypass preextension and open at the inner stop. */
    reset(); drives[LIFT].q=drives[LIFT].target=110000; drives[JAW].q=drives[JAW].target=-12000;
    start_pick(2,1500); finish(); assert(!upper_pick_fault() && pre_count==0 && return_count==1);
    reset(); assert(!upper_pick_start(0,100,0) && !upper_pick_start(1,2001,0));
    wrong_home=true; start_pick(1,2000); finish();
    assert(upper_pick_fault() && !p.touched);
    reset(); bad_voltage=true; start_pick(1,2000); finish();
    assert(upper_pick_fault() && !p.touched);
    uint8_t voltage_id;
    uint16_t voltage_mv;
    upper_pick_voltage_fault(&voltage_id,&voltage_mv);
    assert(voltage_id==1 && voltage_mv==31000);
    assert(upper_pick_inspect_stow(clock_ms));
    upper_pick_voltage_fault(&voltage_id,&voltage_mv);
    assert(voltage_id==1 && voltage_mv==31000);
    finish();
    assert(upper_pick_fault());
    reset(); drives[JAW].ma=598; start_pick(1,1000); finish();
    assert(!strcmp(upper_pick_phase(),"JAW_START_CURRENT") && !p.touched && !stop_requests);
    reset(); skip_slide=true; start_pick(2,2000); finish();
    assert(!strcmp(upper_pick_phase(),"CAN2_TIMEOUT") && !p.touched);
    /* Mailbox 0 TERR + a new ACK error in this request. Foreign mailbox 2 has TXOK. */
    reset(); sim_tsr|=3u<<16; injected_status=9; injected_esr=0x80030u;
    start_pick(1,1000); finish();
    assert(!strcmp(upper_pick_phase(),"CAN2_NO_ACK") && !p.touched && tx_count==1);
    /* Prior ACK error, this send only lost arbitration. */
    reset(); sim_esr=0x80030u; injected_status=5; injected_esr=0x80070u;
    start_pick(1,1000); finish();
    assert(!strcmp(upper_pick_phase(),"CAN2_TX_ERROR") && !p.touched && tx_count==1);
    /* An outstanding unrelated mailbox makes the controller-wide LEC ambiguous. */
    reset(); sim_tsr&=~(1u<<28); injected_status=9; injected_esr=0x80030u;
    start_pick(1,1000); finish();
    assert(!strcmp(upper_pick_phase(),"CAN2_TX_ERROR") && tx_count==1);
    reset(); injected_status=9; injected_esr=0xff0034u; start_pick(1,1000); finish();
    assert(!strcmp(upper_pick_phase(),"CAN2_BUS_OFF") && !p.touched && tx_count==1);
    reset(); sim_esr=4u; start_pick(1,1000); finish();
    assert(!strcmp(upper_pick_phase(),"CAN2_BUS_OFF") && !tx_count);
    /* A previous fragment's terminal state was overwritten by mailbox reuse.
     * Even if the surviving fragment is TXOK, a lost reply is ambiguous. */
    reset();
    TxTrace incomplete={0}; incomplete.pending=2u; incomplete.unknown=true;
    sim_tsr|=3u<<8;
    assert(!strcmp(timeout_reason(&incomplete),"CAN2_TX_UNCONFIRMED"));
    reset(); drop_move_reply=true; start_pick(1,1000); finish();
    assert(!upper_pick_busy() && !strcmp(upper_pick_phase(),"CAN2_TIMEOUT") && drives[LIFT].rail_count==1 && drives[SLIDE].stops && drives[JAW].stops);
    assert(!upper_pick_rearm_stow());
    reset(); empty_grip=true; start_pick(1,1000); finish();
    assert(!upper_pick_busy() && !strcmp(upper_pick_phase(),"EMPTY_GRIP") && !pull_count && !drives[JAW].torque);
    reset(); drives[SLIDE].q=drives[SLIDE].target=96135;
    assert(upper_pick_check_stowed(0)); finish();
    assert(!upper_pick_busy() && !upper_pick_stowed() && !upper_pick_fault() && !p.touched);
    drives[SLIDE].q=drives[SLIDE].target=0;
    assert(upper_pick_check_stowed(clock_ms)); finish();
    assert(upper_pick_stowed() && !p.touched);
    empty_grip=true; expected_height=10000; expected_stroke=61000;
    assert(upper_pick_start_row(1,1000,clock_ms)); finish();
    assert(upper_pick_empty() && upper_pick_stowed() && !pull_count && return_count==1);
    assert(!drives[SLIDE].q && !drives[JAW].torque);
    empty_grip=false; expected_height=110000; expected_stroke=30500;
    expected_pre=6100; /* 50 mm commanded with final 40 mm reserved. */
    assert(upper_pick_start_row(2,500,clock_ms)); finish();
    assert(!upper_pick_empty() && upper_pick_stowed() && pull_count==1 && return_count==2);
    reset(); empty_grip=true; expected_height=10000; expected_stroke=61000;
    assert(upper_pick_start_row(1,1000,clock_ms));
    while (clock_ms<5000 && p.phase!=EMPTY_RETRACT) tick(true);
    assert(p.phase==EMPTY_RETRACT); skip_slide=true; finish();
    assert(upper_pick_fault() && !upper_pick_stowed() && !upper_pick_empty());
    reset(); start_pick(2,1500);
    while (clock_ms<5000 && !drives[JAW].torque) tick(true);
    assert(drives[JAW].torque); tick(false); finish();
    assert(!upper_pick_busy() && !strcmp(upper_pick_phase(),"CHASSIS_MOVED") && !drives[JAW].torque);
    reset(); start_pick(1,1000);
    while (clock_ms<5000 && !p.touched) tick(true);
    upper_pick_abort(); drop_stop=true; finish();
    assert(upper_pick_fault() && upper_pick_busy() && !drives[JAW].torque && drives[SLIDE].stops);
    drop_stop=false; finish();
    assert(!upper_pick_busy() && !strcmp(upper_pick_phase(),"CANCELLED"));
    puts("upper_pick: dual precision high/low/zero/full sequences, home/voltage/CAN errors, empty grip, stop and cancellation passed");
    return 0;
}
