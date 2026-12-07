#ifndef PICK_ETH_NET_H
#define PICK_ETH_NET_H
#include "wire.h"

typedef void (*PickEthPacket)(const VisionPacket *p,uint32_t earliest_rx_ms,uint32_t now);
void pick_eth_net_init(uint32_t now);
void pick_eth_net_poll(uint32_t now,PickEthPacket on_packet,void (*on_lost)(void));
bool pick_eth_net_send(const VisionPacket *p);
bool pick_eth_net_peer(void);

#endif
