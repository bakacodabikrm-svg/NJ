#ifndef PICK_ETH_MAC_H
#define PICK_ETH_MAC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Single foreground owner. init releases control before PHY reset completes.
 * Call poll regularly with the 32-bit HAL millisecond clock. */
void pick_eth_mac_init(const uint8_t address[6], uint32_t now);
void pick_eth_mac_poll(uint32_t now);
bool pick_eth_mac_link(void);
const char *pick_eth_mac_state(void);

/* Frames include the Ethernet header but no FCS.
 * RX consumes at most one descriptor. 0 = empty, SIZE_MAX = discarded.
 * TX copies the frame before returning; false = no frame was queued. */
size_t pick_eth_mac_receive(uint8_t *out, size_t capacity);
bool pick_eth_mac_send(const uint8_t *frame, size_t size);

#endif
