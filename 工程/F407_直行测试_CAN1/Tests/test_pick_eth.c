/* End-to-end frames through the production UDP network and X5 job logic.
 * Only the Ethernet DMA and physical stop/arm callbacks are replaced. */
#include "pick_eth_net.h"
#include "pick_eth_mac.h"
#include "x5_station.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
enum { SIZE=72, BODY=42 };
static const uint8_t local[]={2,64,7,0,0,11}, host[]={2,1,2,3,4,10};
static const uint8_t board_ip[]={192,168,127,11}, host_ip[]={192,168,127,10};
static uint8_t in[80],out[80];
static size_t rxlen,txlen;
static uint32_t now=100,earliest;
static unsigned stops,starts,lost,delivered,sent;
static bool up;
static X5Station station;
static X5Feedback feedback;

void pick_eth_mac_init(const uint8_t mac[6],uint32_t ms) { assert(!memcmp(mac,local,6) && ms==now); }
void pick_eth_mac_poll(uint32_t ms) { assert(ms==now); }
bool pick_eth_mac_link(void) { return up; }
const char *pick_eth_mac_state(void) { return up?"LINK":"DOWN"; }
size_t pick_eth_mac_receive(uint8_t *f,size_t cap) {
    size_t n=rxlen; rxlen=0;
    if (n>cap) return SIZE_MAX;
    memcpy(f,in,n); return n;
}
bool pick_eth_mac_send(const uint8_t *f,size_t n) {
    assert(n<=sizeof out && up); memcpy(out,f,n); txlen=n; ++sent; return true;
}
static uint16_t read16(const uint8_t *p) { return (uint16_t)(p[0]*256u+p[1]); }
static void write16(uint8_t *p,unsigned n) { p[0]=(uint8_t)(n>>8); p[1]=(uint8_t)n; }
/* Compute the Internet checksum independently over complete even-length
 * byte arrays. The UDP check includes an explicit 12-byte pseudo-header. */
static uint16_t folded(const uint8_t *s,size_t n) {
    unsigned sum=0; assert(!(n&1));
    for (size_t i=0;i<n;i+=2) { sum+=read16(s+i); sum=(sum&65535u)+(sum>>16); }
    return (uint16_t)~sum;
}
static uint16_t udp_sum(const uint8_t *f) {
    uint8_t packet[50]={0};
    memcpy(packet,f+26,8); packet[9]=17; write16(packet+10,38); memcpy(packet+12,f+34,38);
    return folded(packet,sizeof packet);
}
static void checksums(void) {
    write16(in+24,0); write16(in+24,folded(in+14,20)); write16(in+40,0);
    unsigned sum=udp_sum(in); write16(in+40,sum?sum:65535);
}
static void request(unsigned op,unsigned job) {
    VisionPacket p={0};
    p.op=(uint8_t)op; p.job=p.seq=job;
    if (op==V_PC_PICK) { p.status=V_MARK_LENGTH; p.claw[0]=2; p.claw[1]=1595; }
    memset(in,0,sizeof in); memcpy(in,local,6); memcpy(in+6,host,6); write16(in+12,0x0800);
    in[14]=0x45; write16(in+16,58); write16(in+20,0x4000); in[22]=64; in[23]=17;
    memcpy(in+26,host_ip,4); memcpy(in+30,board_ip,4);
    write16(in+34,32728); write16(in+36,32727); write16(in+38,38);
    wire_encode(in+BODY,&p); checksums(); rxlen=SIZE;
}
static void arm_stop(void) { ++stops; }
static bool arm_begin(uint8_t mark,uint16_t length,uint32_t ms) {
    assert(ms==now && mark==2 && length==1595); ++starts; return true;
}
static void reply(const VisionPacket *p) { (void)pick_eth_net_send(p); }
static const X5Callbacks io={reply,arm_stop,arm_begin,NULL};
static void on_packet(const VisionPacket *p,uint32_t rx,uint32_t ms) {
    VisionPacket fresh=*p;
    assert(ms==now); earliest=rx; ++delivered;
    uint32_t age=now-rx+fresh.age_ms; fresh.age_ms=age>65535?65535:(uint16_t)age;
    x5_request(&station,&io,&fresh,&feedback,ms);
}
static void on_lost(void) { ++lost; x5_station_abort(&station,&io); }
static void poll(void) { ++now; pick_eth_net_poll(now,on_packet,on_lost); }
static VisionPacket last_reply(void) {
    VisionParser parser={0}; VisionPacket p={0};
    assert(txlen==SIZE && !memcmp(out,host,6) && !memcmp(out+6,local,6));
    assert(!memcmp(out+26,board_ip,4) && !memcmp(out+30,host_ip,4));
    assert(read16(out+34)==32727 && read16(out+36)==32728);
    assert(folded(out+14,20)==0 && read16(out+40)!=0 && udp_sum(out)==0);
    for (unsigned i=0;i<WIRE_SIZE;++i) assert(wire_feed(&parser,out[BODY+i],&p)==(i==WIRE_SIZE-1));
    return p;
}
int main(void) {
    up=true; feedback.can_stop=feedback.settled=true;
    pick_eth_net_init(now); poll();
    /* Linux ARP who-has. It may discover the MAC without opening a peer session. */
    memset(in,0,sizeof in); memset(in,255,6); memcpy(in+6,host,6);
    write16(in+12,0x806); write16(in+14,1); write16(in+16,0x800); in[18]=6; in[19]=4;
    write16(in+20,1); memcpy(in+22,host,6); memcpy(in+28,host_ip,4); memcpy(in+38,board_ip,4);
    rxlen=60; poll();
    assert(txlen==60 && read16(out+20)==2 && !memcmp(out,host,6) && !memcmp(out+38,host_ip,4));
    assert(!pick_eth_net_peer() && !delivered && sent==1);
    request(V_STOP_REQUEST,11); poll(); request(V_PC_PICK,11); poll();
    assert(!delivered && !stops && !starts);
    /* Invalid L2, source, port, IP/UDP checksums, fragmentation, wire CRC, extra payload. */
    request(V_JOB_QUERY,11); in[0]^=1; poll();
    request(V_JOB_QUERY,11); in[29]^=2; checksums(); poll();
    request(V_JOB_QUERY,11); in[35]^=2; checksums(); poll();
    request(V_JOB_QUERY,11); in[24]^=1; poll();
    request(V_JOB_QUERY,11); in[41]^=1; poll();
    request(V_JOB_QUERY,11); write16(in+40,0); poll();
    request(V_JOB_QUERY,11); write16(in+20,0x2000); checksums(); poll();
    request(V_JOB_QUERY,11); in[71]^=1; checksums(); poll();
    request(V_JOB_QUERY,11); write16(in+38,40); checksums(); poll();
    request(V_JOB_QUERY,11); rxlen=41; poll();
    request(V_JOB_QUERY,11); rxlen=SIZE_MAX; poll();
    request(V_JOB_QUERY,0); poll();
    assert(!pick_eth_net_peer() && !delivered);
    poll(); uint32_t empty_at=now;
    request(V_JOB_QUERY,11); poll();
    assert(pick_eth_net_peer() && delivered==1 && earliest==empty_at && last_reply().op==V_MOTION);
    request(V_STOP_REQUEST,11); in[11]^=1; poll(); assert(!stops);
    /* A delayed RX ring may not refresh the target age. */
    now+=520; request(V_STOP_REQUEST,11); poll(); assert(!stops);
    poll(); request(V_STOP_REQUEST,11); poll(); assert(stops==1);
    request(V_PC_PICK,11); poll(); assert(starts==1 && last_reply().status==V_PICK_STARTED);
    request(V_PC_PICK,11); poll(); assert(starts==1);
    up=false; poll(); assert(lost==1 && station.current.submitted && !pick_eth_net_peer());
    x5_station_tick(&station,&io,now,false,false);
    up=true; request(V_STOP_REQUEST,12); poll(); assert(stops==1);
    request(V_JOB_QUERY,11); poll(); assert(last_reply().op==V_JOB_RESULT && last_reply().status==1);
    request(V_PC_PICK,11); poll(); assert(starts==1 && last_reply().op==V_JOB_RESULT);
    request(V_STOP_REQUEST,12); poll(); assert(stops==2);
    up=false; poll(); assert(lost==2 && !station.current.job);
    assert(!pick_eth_net_send(&(VisionPacket){0})); /* Nothing accumulated for reconnection. */
    puts("pick_eth: ARP, checksums, peer discovery, stale queue age, duplicate job, reconnect and job recovery passed");
    return 0;
}
