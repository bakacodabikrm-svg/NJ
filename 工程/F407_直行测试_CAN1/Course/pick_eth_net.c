/* Single IPv4 peer on a direct RMII link. No heap, timers that queue a target,
 * forwarding, reassembly, or socket waits. Each UDP payload is a complete
 * console-format v2 message with its own CRC. */
#include "pick_eth_net.h"
#include "pick_eth_mac.h"
#include <string.h>

enum { ETH=14, IP=20, UDP=8, ARP=28, UDP_LEN=UDP+WIRE_SIZE, IP_LEN=IP+UDP_LEN,
       FRAME_LEN=ETH+IP_LEN, LOCAL_PORT=32727, HOST_PORT=32728 };
static const uint8_t local_mac[]={0x02,0x40,0x07,0,0,0x0b}, broadcast[]={255,255,255,255,255,255};
static const uint8_t board_ip[]={192,168,127,11}, host_ip[]={192,168,127,10};
static uint8_t peer_mac[6];
static uint16_t packet_id;
static uint32_t last_empty;
static bool linked, bound;

static uint16_t get16(const uint8_t *b) { return (uint16_t)((uint16_t)b[0]<<8|b[1]); }
static void put16(uint8_t *b,uint16_t n) { b[0]=(uint8_t)(n>>8); b[1]=(uint8_t)n; }
static uint32_t sum_words(const uint8_t *b,unsigned len,uint32_t sum) {
    while (len>=2) { sum+=get16(b); b+=2; len-=2; }
    return len ? sum+((uint16_t)*b<<8) : sum;
}
static uint16_t checksum(uint32_t sum) {
    while (sum>>16) sum=(sum&65535u)+(sum>>16);
    return (uint16_t)~sum;
}
static uint16_t udp_checksum(const uint8_t *ip,const uint8_t *udp) {
    uint32_t pseudo=sum_words(ip+12,8,17+UDP_LEN);
    return checksum(sum_words(udp,UDP_LEN,pseudo));
}
static bool acceptable_mac(const uint8_t *m) {
    static const uint8_t zero[6]={0};
    return !(m[0]&1) && memcmp(m,zero,6) && memcmp(m,local_mac,6) && (!bound || !memcmp(m,peer_mac,6));
}
void pick_eth_net_init(uint32_t now) {
    bound=linked=false; packet_id=0; last_empty=now;
    pick_eth_mac_init(local_mac,now);
}
bool pick_eth_net_peer(void) { return bound; }
static void arp_reply(const uint8_t *f,size_t length) {
    const uint8_t *a=f+ETH;
    if (length<ETH+ARP || (memcmp(f,broadcast,6) && memcmp(f,local_mac,6)) ||
        get16(a)!=1 || get16(a+2)!=0x0800 || a[4]!=6 || a[5]!=4 || get16(a+6)!=1 ||
        memcmp(a+8,f+6,6) || memcmp(a+14,host_ip,4) || memcmp(a+24,board_ip,4)) return;
    uint8_t reply[60]={0};
    memcpy(reply,f+6,6); memcpy(reply+6,local_mac,6); put16(reply+12,0x0806);
    uint8_t *out=reply+ETH;
    memcpy(out,a,6); put16(out+6,2);
    memcpy(out+8,local_mac,6); memcpy(out+14,board_ip,4);
    memcpy(out+18,f+6,6); memcpy(out+24,host_ip,4);
    (void)pick_eth_mac_send(reply,sizeof reply);
}
bool pick_eth_net_send(const VisionPacket *p) {
    if (!bound || !pick_eth_mac_link()) return false;
    uint8_t f[FRAME_LEN]={0}, *ip=f+ETH, *udp=ip+IP;
    memcpy(f,peer_mac,6); memcpy(f+6,local_mac,6); put16(f+12,0x0800);
    ip[0]=0x45; put16(ip+2,IP_LEN); put16(ip+4,++packet_id); put16(ip+6,0x4000);
    ip[8]=64; ip[9]=17; memcpy(ip+12,board_ip,4); memcpy(ip+16,host_ip,4);
    put16(ip+10,checksum(sum_words(ip,IP,0)));
    put16(udp,LOCAL_PORT); put16(udp+2,HOST_PORT); put16(udp+4,UDP_LEN);
    wire_encode(udp+UDP,p);
    uint16_t cs=udp_checksum(ip,udp);
    put16(udp+6,cs ? cs : 0xffff);
    return pick_eth_mac_send(f,sizeof f);
}
static bool decode_datagram(const uint8_t *f,size_t length,VisionPacket *p) {
    const uint8_t *ip=f+ETH, *udp=ip+IP;
    if (length<FRAME_LEN || memcmp(f,local_mac,6) || ip[0]!=0x45 || get16(ip+2)!=IP_LEN ||
        (get16(ip+6)&0xbfff) || !ip[8] || ip[9]!=17 || memcmp(ip+12,host_ip,4) ||
        memcmp(ip+16,board_ip,4) || checksum(sum_words(ip,IP,0)) || get16(udp)!=HOST_PORT ||
        get16(udp+2)!=LOCAL_PORT || get16(udp+4)!=UDP_LEN || !get16(udp+6) || udp_checksum(ip,udp)) return false;
    VisionParser parser={0};
    const uint8_t *data=udp+UDP;
    if (data[0]!=0xa5 || data[1]!=0x5a) return false;
    for (unsigned i=0;i<WIRE_SIZE;++i) if (wire_feed(&parser,data[i],p)) return i==WIRE_SIZE-1;
    return false;
}
static bool discovery(const VisionPacket *p) {
    return p->op==V_JOB_QUERY && !p->side && !p->status && p->job && p->job==p->seq &&
           !p->xyz[0] && !p->xyz[1] && !p->xyz[2] && !p->claw[0] && !p->claw[1] && !p->claw[2];
}
void pick_eth_net_poll(uint32_t now,PickEthPacket on_packet,void (*on_lost)(void)) {
    pick_eth_mac_poll(now);
    bool up=pick_eth_mac_link();
    if (!up) {
        bool was_bound=bound;
        linked=bound=false; last_empty=now;
        if (was_bound) on_lost();
        return;
    }
    if (!linked) { linked=true; last_empty=now; }
    /* MAC returns SIZE_MAX for a consumed, unusable descriptor and zero only
     * for an empty RX ring. Date a queued command no later than the last
     * confirmed empty ring, so congestion cannot freshen a camera frame. */
    uint8_t f[FRAME_LEN];
    size_t n=pick_eth_mac_receive(f,sizeof f);
    if (!n) { last_empty=now; return; }
    if (n>sizeof f || n<ETH || !acceptable_mac(f+6)) return;
    if (get16(f+12)==0x0806) { arp_reply(f,n); return; }
    if (get16(f+12)!=0x0800) return;
    VisionPacket p;
    if (!decode_datagram(f,n,&p)) return;
    if (!bound) {
        if (!discovery(&p)) return;
        memcpy(peer_mac,f+6,6); bound=true;
    }
    on_packet(&p,last_empty,now);
}
