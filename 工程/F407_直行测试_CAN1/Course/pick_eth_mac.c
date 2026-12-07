/* Qiming F407ZG V6.1, schematic sheets 1/2: LAN8720A, B1 closed for PA1 REF_CLK.
 * STM32 RM0090 Ethernet normal descriptors; LAN8720A DS00002165B clause 22 PHY.
 * No ETH interrupt, heap allocation, synchronous MDIO wait or HAL_Delay. */
#include "pick_eth_mac.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_eth.h"
#include <string.h>

enum { RX_COUNT = 4, TX_COUNT = 2, BUFFER_SIZE = 1536, MAX_FRAME = 1514 };
enum Phase {
    RESET_LOW, PHY_SETTLING, DMA_RESET, ID_FIRST, ID_SECOND, RESTART_AUTONEG,
    STATUS_LATCHED, STATUS_NOW, READ_MODE, MAC_FLUSH, DMA_START, RETRY
};
enum { BMCR=0, BMSR=1, PHYID1=2, PHYID2=3, PHY_SPECIAL=31,
       LINK_BIT=0x0004, AN_COMPLETE=0x0020, AN_ENABLE_RESTART=0x1200 };

typedef struct {
    volatile uint32_t status;
    uint32_t control, buffer, next;
} Descriptor;
/* The target scatter file places all RW/ZI in DMA-accessible 0x2000.... SRAM.
 * The F407 has no data cache. Each buffer starts on a word boundary. */
static Descriptor rx_ring[RX_COUNT], tx_ring[TX_COUNT];
static uint32_t rx_data[RX_COUNT][BUFFER_SIZE / 4], tx_data[TX_COUNT][BUFFER_SIZE / 4];
static uint8_t mac_addr[6], phy_address, current_mode;
static unsigned rx_next, tx_next;
static enum Phase phase;
static bool online, mdio_pending;
static uint32_t due, mdio_since;
static const char *detail = "uninitialized";

static void later(enum Phase next, uint32_t now, uint32_t delay) {
    phase = next;
    due = now + delay;
}
static void retry(uint32_t now, const char *why) {
    online = false;
    mdio_pending = false;
    detail = why;
    /* Discard any queued frames from the old link before reusing descriptors. */
    __HAL_RCC_ETHMAC_FORCE_RESET();
    later(RETRY, now, 750);
}
static void reset_low(uint32_t now) {
    online = false;
    mdio_pending = false;
    phy_address = 0;
    detail = "phy-reset";
    __HAL_RCC_ETHMAC_FORCE_RESET();
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, GPIO_PIN_RESET);
    later(RESET_LOW, now, 5);
}

void pick_eth_mac_init(const uint8_t address[6], uint32_t now) {
    GPIO_InitTypeDef io = {0};
    memcpy(mac_addr, address, sizeof mac_addr);
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_ETH_CLK_ENABLE();
    reset_low(now);
    io.Pin = GPIO_PIN_2;
    io.Mode = GPIO_MODE_OUTPUT_PP;
    io.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &io);
    /* RMII selection must be established before releasing the MAC reset. */
    SET_BIT(SYSCFG->PMC, SYSCFG_PMC_MII_RMII_SEL);
    (void)SYSCFG->PMC;
    io.Mode = GPIO_MODE_AF_PP;
    io.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    io.Alternate = GPIO_AF11_ETH;
    io.Pin = GPIO_PIN_1 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOA, &io);
    io.Pin = GPIO_PIN_2;  /* MDIO, idle high */
    io.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &io);
    io.Pull = GPIO_NOPULL;
    io.Pin = GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOC, &io);
    io.Pin = GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14;
    HAL_GPIO_Init(GPIOG, &io);
}

static uint32_t dma_address(const void *p) {
    return (uint32_t)(uintptr_t)p;
}
static void start_mac(uint16_t mode, uint32_t now) {
    /* Called only after completed SW reset and negotiation. All descriptors
     * are software-owned here, regardless of the preceding cable session. */
    rx_next = tx_next = 0;
    for (unsigned i = 0; i < RX_COUNT; ++i) {
        rx_ring[i].buffer = dma_address(rx_data[i]);
        rx_ring[i].next = dma_address(&rx_ring[(i+1) % RX_COUNT]);
        rx_ring[i].control = ETH_DMARXDESC_RCH | BUFFER_SIZE;
        rx_ring[i].status = ETH_DMARXDESC_OWN;
    }
    for (unsigned i = 0; i < TX_COUNT; ++i) {
        tx_ring[i].buffer = dma_address(tx_data[i]);
        tx_ring[i].next = dma_address(&tx_ring[(i+1) % TX_COUNT]);
        tx_ring[i].control = 0;
        tx_ring[i].status = ETH_DMATXDESC_TCH;
    }
    __DMB();
    ETH->DMAIER = 0;
    ETH->DMABMR = ETH_DMABMR_AAB | ETH_DMABMR_PBL_4Beat;
    ETH->DMARDLAR = dma_address(rx_ring);
    ETH->DMATDLAR = dma_address(tx_ring);
    ETH->MACA0HR = (uint32_t)mac_addr[4] | ((uint32_t)mac_addr[5] << 8);
    ETH->MACA0LR = (uint32_t)mac_addr[0] | ((uint32_t)mac_addr[1] << 8) |
                   ((uint32_t)mac_addr[2] << 16) | ((uint32_t)mac_addr[3] << 24);
    ETH->MACFFR = 0; /* Local unicast and broadcast (ARP). */
    current_mode = (uint8_t)mode;
    ETH->MACCR = ((mode & 2) ? ETH_MACCR_FES : 0u) | ((mode & 4) ? ETH_MACCR_DM : 0u)
                 | ETH_MACCR_TE | ETH_MACCR_RE;
    ETH->DMAOMR = ETH_DMAOMR_TSF | ETH_DMAOMR_RSF;
    /* Separate repeated writes by at least a tick (STM32F407 ES0182). */
    later(MAC_FLUSH, now, 1);
}

/* One MDIO transaction spans foreground iterations. RCC HCLK is 168 MHz;
 * HCLK/102 gives MDC = 1.65 MHz. Retry a disconnected/unclocked PHY later. */
static bool mdio(unsigned reg, bool write, uint16_t *value, uint32_t now) {
    if (!mdio_pending) {
        if (write) ETH->MACMIIDR = *value;
        ETH->MACMIIAR = ((uint32_t)phy_address << ETH_MACMIIAR_PA_Pos) |
                        ((uint32_t)reg << ETH_MACMIIAR_MR_Pos) | ETH_MACMIIAR_CR_Div102 |
                        (write ? ETH_MACMIIAR_MW : 0u) | ETH_MACMIIAR_MB;
        mdio_since = now;
        mdio_pending = true;
        return false;
    }
    if (ETH->MACMIIAR & ETH_MACMIIAR_MB) {
        if (now-mdio_since > 20) retry(now, "mdio-timeout");
        return false;
    }
    if (!write) *value = (uint16_t)ETH->MACMIIDR;
    mdio_pending = false;
    return true;
}
static void next_phy(uint32_t now) {
    if (!phy_address) {
        phy_address = 1; /* Only PHYAD0 is strap-selectable on LAN8720A. */
        later(ID_FIRST, now, 1);
    } else retry(now, "lan8720-not-found");
}
void pick_eth_mac_poll(uint32_t now) {
    if (online && (ETH->DMASR & ETH_DMASR_FBES)) { retry(now, "dma-bus-error"); return; }
    if ((int32_t)(now - due) < 0) return;
    uint16_t value = 0;
    switch (phase) {
    case RETRY:
        reset_low(now);
        break;
    case RESET_LOW:
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, GPIO_PIN_SET);
        __HAL_RCC_ETHMAC_RELEASE_RESET();
        later(PHY_SETTLING, now, 50);
        break;
    case PHY_SETTLING:
        ETH->DMABMR = ETH_DMABMR_SR;
        detail = "rmii-reset";
        later(DMA_RESET, now, 1);
        break;
    case DMA_RESET:
        if (ETH->DMABMR & ETH_DMABMR_SR) {
            if (now - due >= 100) retry(now, "missing-ref-clock/check-B1");
        } else later(ID_FIRST, now, 1);
        break;
    case ID_FIRST:
        if (!mdio(PHYID1, false, &value, now)) break;
        if (value == 0x0007) later(ID_SECOND, now, 1);
        else next_phy(now);
        break;
    case ID_SECOND:
        if (!mdio(PHYID2, false, &value, now)) break;
        if ((value & 0xfff0) == 0xc0f0) later(RESTART_AUTONEG, now, 1);
        else next_phy(now);
        break;
    case RESTART_AUTONEG:
        value = AN_ENABLE_RESTART;
        if (mdio(BMCR, true, &value, now)) {
            detail = "waiting-for-link";
            later(STATUS_LATCHED, now, 50);
        }
        break;
    case STATUS_LATCHED:
    case STATUS_NOW:
        if (!mdio(BMSR, false, &value, now)) break;
        if (value == 0 || value == 0xffff) { retry(now, "phy-no-response"); break; }
        if (online && !(value & LINK_BIT)) { retry(now, "link-lost"); break; }
        /* Basic status Link is latch-low. While idle, read twice before
         * starting. While online, a latched disconnect invalidates the session. */
        if (phase == STATUS_LATCHED) later(STATUS_NOW, now, 1);
        else if ((value & (LINK_BIT | AN_COMPLETE)) == (LINK_BIT | AN_COMPLETE))
            later(READ_MODE, now, 1);
        else if (online) retry(now, "autoneg-restarted");
        else later(STATUS_LATCHED, now, 80);
        break;
    case READ_MODE: {
        if (!mdio(PHY_SPECIAL, false, &value, now)) break;
        uint16_t mode = (value >> 2) & 7u;
        if (!(value & 0x1000u) || (mode != 1 && mode != 2 && mode != 5 && mode != 6)) {
            if (online) retry(now, "phy-mode-lost");
            else later(STATUS_LATCHED, now, 80);
        } else if (!online) start_mac(mode, now);
        else if (mode != current_mode) retry(now, "phy-mode-changed");
        else later(STATUS_LATCHED, now, 50);
        break;
    }
    case MAC_FLUSH:
        ETH->DMAOMR |= ETH_DMAOMR_FTF;
        later(DMA_START, now, 1);
        break;
    case DMA_START:
        if (ETH->DMAOMR & ETH_DMAOMR_FTF) {
            if (now - due >= 100) retry(now, "dma-flush-timeout");
            break;
        }
        ETH->DMAOMR |= ETH_DMAOMR_ST | ETH_DMAOMR_SR;
        online = true;
        detail = (current_mode == 6 ? "100M-full" : current_mode == 2 ? "100M-half"
                                    : current_mode == 5 ? "10M-full" : "10M-half");
        later(STATUS_LATCHED, now, 50);
        break;
    }
}
bool pick_eth_mac_link(void) { return online; }
const char *pick_eth_mac_state(void) { return detail; }

size_t pick_eth_mac_receive(uint8_t *out, size_t capacity) {
    if (!online) return 0;
    Descriptor *desc = &rx_ring[rx_next];
    uint32_t status = desc->status;
    if (status & ETH_DMARXDESC_OWN) return 0;
    __DMB();
    unsigned wire_size = (status & ETH_DMARXDESC_FL) >> 16; /* Includes FCS. */
    size_t length = SIZE_MAX;
    uint32_t flags = ETH_DMARXDESC_ES | ETH_DMARXDESC_FS | ETH_DMARXDESC_LS;
    if ((status & flags) == (ETH_DMARXDESC_FS | ETH_DMARXDESC_LS) &&
        wire_size >= 18 && wire_size <= MAX_FRAME + 4 && wire_size-4 <= capacity) {
        length = wire_size - 4;
        memcpy(out, rx_data[rx_next], length);
    }
    __DMB();
    desc->status = ETH_DMARXDESC_OWN;
    __DSB();
    rx_next = (rx_next+1) % RX_COUNT;
    if (ETH->DMASR & ETH_DMASR_RBUS) {
        ETH->DMASR = ETH_DMASR_RBUS;
        ETH->DMARPDR = 0;
    }
    return length;
}
bool pick_eth_mac_send(const uint8_t *frame, size_t size) {
    if (!online || size < 14 || size > MAX_FRAME) return false;
    Descriptor *desc = &tx_ring[tx_next];
    if (desc->status & ETH_DMATXDESC_OWN) return false;
    __DMB();
    memcpy(tx_data[tx_next], frame, size);
    desc->control = (uint32_t)size;
    __DMB();
    desc->status = ETH_DMATXDESC_OWN | ETH_DMATXDESC_TCH | ETH_DMATXDESC_FS | ETH_DMATXDESC_LS;
    __DSB();
    tx_next = (tx_next+1) % TX_COUNT;
    ETH->DMASR = ETH_DMASR_TBUS;
    ETH->DMATPDR = 0;
    return true;
}
