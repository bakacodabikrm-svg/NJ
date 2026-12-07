#include "stm32f4xx_hal.h"
#include "app.h"
#include "platform.h"
#ifdef COURSE_X5_ETH
#include "pick_eth_net.h"
#include "wit_imu.h"
#endif
#include <string.h>

#ifndef GYRO_BAUD
#define GYRO_BAUD 9600U
#endif
static CAN_HandleTypeDef can1;
static UART_HandleTypeDef gyro, console;
typedef struct { uint32_t ms; uint8_t value; } Byte;
typedef struct {
    Byte items[1024];
    volatile unsigned head, tail;
} RxQueue;
static RxQueue gyro_rx, console_rx;
static volatile GyroRxStats gyro_stats;
static bool watch_gyro_rx;
#ifdef COURSE_X5_ETH
enum { GYRO_DMA_SIZE=512 };
static volatile uint8_t gyro_dma_rx[GYRO_DMA_SIZE];
static unsigned gyro_dma_tail;
#define GYRO_DMA_FLAGS (DMA_LISR_FEIF1|DMA_LISR_DMEIF1|DMA_LISR_TEIF1|DMA_LISR_HTIF1|DMA_LISR_TCIF1)
#endif
static char tx[1024];
static unsigned tx_in, tx_out;

static void check(HAL_StatusTypeDef result) {
    if (result != HAL_OK) for (;;) { }
}
void SysTick_Handler(void) { HAL_IncTick(); }
static void clock_init(void) {
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 336;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 7;
    check(HAL_RCC_OscConfig(&osc));
    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;
    check(HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5));
}
static void af(GPIO_TypeDef *port, uint16_t pins, uint32_t alternate) {
    GPIO_InitTypeDef io = {0};
    io.Pin = pins;
    io.Mode = GPIO_MODE_AF_PP;
    io.Pull = GPIO_PULLUP;
    io.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    io.Alternate = alternate;
    HAL_GPIO_Init(port, &io);
}
static void pins_init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    af(GPIOA, GPIO_PIN_11 | GPIO_PIN_12, GPIO_AF9_CAN1);
    af(GPIOC, GPIO_PIN_12, GPIO_AF8_UART5);
    af(GPIOD, GPIO_PIN_2, GPIO_AF8_UART5);
    af(GPIOC, GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF8_USART6);
    GPIO_InitTypeDef key = {0};
    key.Pin = GPIO_PIN_8 | GPIO_PIN_9;
#ifdef COURSE_X5_ETH
    key.Pin |= GPIO_PIN_6 | GPIO_PIN_7;
#endif
    key.Mode = GPIO_MODE_INPUT;
    key.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOF, &key);
    GPIO_InitTypeDef led = {0};
    led.Pin = GPIO_PIN_3;
    led.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOE, &led);
}
void platform_ready_led(bool on) {
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
static void can_init_prescaler(uint32_t prescaler) {
    CAN_FilterTypeDef filter = {0};
    if (can1.Instance == CAN1) {
        HAL_CAN_Stop(&can1);
        HAL_CAN_DeInit(&can1);
    }
    __HAL_RCC_CAN1_CLK_ENABLE();
    can1.Instance = CAN1;
    can1.Init.Mode = CAN_MODE_NORMAL;
    /* 42 MHz PCLK1 / (prescaler * 14 TQ): 3->1M, 6->500K, 12->250K, 24->125K. */
    can1.Init.Prescaler = prescaler;
    can1.Init.SyncJumpWidth = CAN_SJW_2TQ;
    can1.Init.TimeSeg1 = CAN_BS1_10TQ;
    can1.Init.TimeSeg2 = CAN_BS2_3TQ;
    can1.Init.AutoBusOff = ENABLE;
    can1.Init.TransmitFifoPriority = ENABLE;
    check(HAL_CAN_Init(&can1));
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;
    filter.FilterIdLow = CAN_ID_EXT;
    filter.FilterMaskIdLow = CAN_ID_EXT | CAN_RTR_REMOTE;
    check(HAL_CAN_ConfigFilter(&can1, &filter));
    check(HAL_CAN_Start(&can1));
}
static void can_init(void) {
#ifdef COURSE_X5_ETH
    can_init_prescaler(3u);
#else
    can_init_prescaler(6u);
#endif
}
#ifdef COURSE_X5_ETH
static bool can1_wait_rx(uint32_t wait_ms, mc_frame_t *out) {
    uint32_t start = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start) < wait_ms) {
        if (HAL_CAN_GetRxFifoFillLevel(&can1, CAN_RX_FIFO0)) {
            CAN_RxHeaderTypeDef h;
            if (HAL_CAN_GetRxMessage(&can1, CAN_RX_FIFO0, &h, out->data) == HAL_OK &&
                h.IDE == CAN_ID_EXT && h.RTR == CAN_RTR_DATA) {
                out->id = h.ExtId;
                out->dlc = (uint8_t)h.DLC;
                return true;
            }
        }
    }
    return false;
}
static void can1_drain_rx(void) {
    CAN_RxHeaderTypeDef h;
    uint8_t dump[8];
    while (HAL_CAN_GetRxFifoFillLevel(&can1, CAN_RX_FIFO0)) {
        if (HAL_CAN_GetRxMessage(&can1, CAN_RX_FIFO0, &h, dump) != HAL_OK) break;
    }
}
static void can1_rescue_id1_baud(void) {
    static const uint32_t prescalers[] = {6u, 12u, 24u};
    mc_frame_t f = {0};
    can1_drain_rx();
    f.id = 0x100u; f.dlc = 2u; f.data[0] = 0x1Au; f.data[1] = 0x6Bu;
    if (platform_can_send(NULL, &f)) {
        mc_frame_t r;
        uint32_t start = HAL_GetTick();
        while ((uint32_t)(HAL_GetTick() - start) < 35u) {
            if (can1_wait_rx(5u, &r) && r.id == 0x100u && r.dlc >= 3u &&
                r.data[0] == 0x1Au && r.data[r.dlc - 1u] == 0x6Bu)
                return;
        }
    }
    bool rescued = false;
    for (unsigned p = 0; p < sizeof prescalers / sizeof prescalers[0] && !rescued; ++p) {
        can_init_prescaler(prescalers[p]);
        HAL_Delay(5u);
        for (unsigned attempt = 0; attempt < 12u && !rescued; ++attempt) {
            can1_drain_rx();
            mc_frame_t q = {0};
            q.id = 0x100u; q.dlc = 3u; q.data[0] = 0x42u; q.data[1] = 0x6Cu; q.data[2] = 0x6Bu;
            if (!platform_can_send(NULL, &q)) {
                can_init_prescaler(prescalers[p]);
                HAL_Delay(2u);
                continue;
            }
            uint8_t buf[36], part = 0, used = 0;
            bool malformed = false, complete = false;
            mc_frame_t r;
            uint32_t start = HAL_GetTick();
            while ((uint32_t)(HAL_GetTick() - start) < 25u && !malformed && !complete) {
                if (!can1_wait_rx(5u, &r)) continue;
                if ((r.id >> 8) != 1u || r.dlc < 2u || r.data[0] != 0x42u) continue;
                if ((r.id & 255u) != part || (unsigned)used + r.dlc - 1u > sizeof buf) {
                    malformed = true; break;
                }
                memcpy(buf + used, r.data + 1, r.dlc - 1u);
                used += (uint8_t)(r.dlc - 1u);
                ++part;
                if ((used == 35u && buf[0] == 0x25u) || (used == 31u && buf[0] == 0x21u))
                    complete = true;
            }
            if (!complete || malformed) continue;
            if (used == 35u && buf[0] == 0x25u && buf[1] == 0x18u && buf[34] == 0x6Bu) {
                buf[0] = 0xD1u; buf[1] = 1u; buf[3] = 1u; buf[9] = 1u;
                buf[14] = (uint8_t)(5000u >> 8); buf[15] = (uint8_t)(5000u & 0xFFu);
                buf[21] = 9u; buf[22] = 0u; buf[23] = 1u; buf[25] = 0u;
                for (unsigned k = 0; k < 5u; ++k) {
                    mc_frame_t w = {0};
                    w.id = 0x100u | k; w.dlc = 8u; w.data[0] = 0x48u;
                    memcpy(w.data + 1, buf + k * 7u, 7u);
                    platform_can_send(NULL, &w);
                    HAL_Delay(2u);
                }
                HAL_Delay(90u);
                platform_uart_write("CANRESCUE id=1 X->1M\r\n");
                rescued = true;
            } else if (used == 31u && buf[0] == 0x21u && buf[1] == 0x15u && buf[30] == 0x6Bu) {
                buf[0] = 0xD1u; buf[1] = 1u;
                buf[17] = 9u; buf[18] = 0u; buf[19] = 0u; buf[20] = 1u; buf[21] = 0u;
                for (unsigned k = 0; k < 5u; ++k) {
                    mc_frame_t w = {0};
                    w.id = 0x100u | k;
                    w.dlc = (k == 4u) ? 4u : 8u;
                    w.data[0] = 0x48u;
                    memcpy(w.data + 1, buf + k * 7u, w.dlc - 1u);
                    platform_can_send(NULL, &w);
                    HAL_Delay(2u);
                }
                HAL_Delay(90u);
                mc_frame_t sw = {0};
                sw.id = 0x100u; sw.dlc = 5u;
                sw.data[0] = 0xD5u; sw.data[1] = 0x69u; sw.data[2] = 0x01u; sw.data[3] = 0x00u; sw.data[4] = 0x6Bu;
                platform_can_send(NULL, &sw);
                HAL_Delay(120u);
                platform_uart_write("CANRESCUE id=1 EMM->1M\r\n");
                rescued = true;
            }
        }
    }
    can_init_prescaler(3u);
    HAL_Delay(10u);
}
#endif
bool platform_can_send(void *ctx, const mc_frame_t *f) {
    CAN_TxHeaderTypeDef h = {0};
    uint32_t box;
    (void)ctx;
    h.IDE = CAN_ID_EXT;
    h.RTR = CAN_RTR_DATA;
    h.ExtId = f->id;
    h.DLC = f->dlc;
    return !(CAN1->ESR & CAN_ESR_BOFF) && HAL_CAN_GetTxMailboxesFreeLevel(&can1) &&
           HAL_CAN_AddTxMessage(&can1, &h, (uint8_t *)f->data, &box) == HAL_OK;
}
bool platform_can_send_optional(const mc_frame_t *f) {
    return HAL_CAN_GetTxMailboxesFreeLevel(&can1)==3u && platform_can_send(NULL,f);
}
static void uart_init(UART_HandleTypeDef *u, USART_TypeDef *port, uint32_t baud, IRQn_Type irq) {
    u->Instance = port;
    u->Init.BaudRate = baud;
    u->Init.WordLength = UART_WORDLENGTH_8B;
    u->Init.StopBits = UART_STOPBITS_1;
    u->Init.Parity = UART_PARITY_NONE;
    u->Init.Mode = UART_MODE_TX_RX;
    u->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    u->Init.OverSampling = UART_OVERSAMPLING_16;
    check(HAL_UART_Init(u));
    HAL_NVIC_SetPriority(irq, 2, 0);
    HAL_NVIC_EnableIRQ(irq);
    __HAL_UART_ENABLE_IT(u, UART_IT_RXNE);
}
static bool enqueue_rx(RxQueue *q,uint8_t value,uint32_t now) {
    unsigned next = (q->head + 1) % (sizeof q->items/sizeof q->items[0]);
    if (next == q->tail) {
        if (q == &gyro_rx) ++gyro_stats.queue_drops;
        return false;
    }
    q->items[q->head].ms = now;
    q->items[q->head].value = value;
    __DMB();
    q->head = next;
    return true;
}
static bool read_rx(USART_TypeDef *port, RxQueue *q) {
    uint32_t status = port->SR;
    if (!(status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)))
        return false;
    uint8_t value = (uint8_t)port->DR; /* SR then DR clears RXNE and overrun */
    uint32_t now = HAL_GetTick();
    uint32_t line_error = status & (USART_SR_FE | USART_SR_NE | USART_SR_PE);
    if (q == &gyro_rx) {
        if (status & USART_SR_RXNE) { ++gyro_stats.bytes; gyro_stats.last_ms = now; }
        if (status & USART_SR_ORE) ++gyro_stats.overruns;
        if (line_error) ++gyro_stats.line_errors;
    }
    return (status & USART_SR_RXNE) && !line_error && enqueue_rx(q,value,now);
}
void platform_watch_gyro_rx(void) {
    if (gyro.Init.BaudRate>=230400u) return; /* RXNE already observes every byte. */
    /* Observe the input independently of USART6. PC7 stays in AF8 mode. */
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    MODIFY_REG(SYSCFG->EXTICR[1], SYSCFG_EXTICR2_EXTI7, SYSCFG_EXTICR2_EXTI7_PC);
    CLEAR_BIT(EXTI->RTSR, GPIO_PIN_7);
    SET_BIT(EXTI->FTSR, GPIO_PIN_7);
    EXTI->PR = GPIO_PIN_7;
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    SET_BIT(EXTI->IMR, GPIO_PIN_7);
    watch_gyro_rx = true;
}
void EXTI9_5_IRQHandler(void) {
    if (EXTI->PR & GPIO_PIN_7) {
        EXTI->PR = GPIO_PIN_7;
        gyro_stats.last_edge_ms = HAL_GetTick();
        ++gyro_stats.edges;
    }
}
static void service_gyro_rx(void) {
    /* USART6 normally preempts this code. If a byte remains pending,
       serialize with the IRQ and recheck SR before touching DR. */
    if (!(USART6->SR & (USART_SR_RXNE | USART_SR_ORE))) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (read_rx(USART6, &gyro_rx)) ++gyro_stats.polled_bytes;
    __set_PRIMASK(mask);
}
void platform_read_gyro_stats(GyroRxStats *out, bool reset_peaks) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = gyro_stats;
    out->baud=gyro.Init.BaudRate;
    if (reset_peaks) gyro_stats.parse_lag_ms = gyro_stats.tick_gap_ms = gyro_stats.can_ms = 0;
    __set_PRIMASK(mask);
    uint32_t cr1 = USART6->CR1;
    out->rx_enable = (cr1 & USART_CR1_UE ? 1u : 0u) | (cr1 & USART_CR1_RE ? 2u : 0u) |
                     (cr1 & USART_CR1_RXNEIE ? 4u : 0u) | (NVIC_GetEnableIRQ(USART6_IRQn) ? 8u : 0u);
}
void UART5_IRQHandler(void) { (void)read_rx(UART5, &console_rx); }
#ifndef COURSE_X5_ETH
void USART6_IRQHandler(void) { (void)read_rx(USART6, &gyro_rx); }
#endif
static bool take(RxQueue *q, Byte *b) {
    if (q->tail == q->head) return false;
    __DMB();
    *b = q->items[q->tail];
    __DMB();
    q->tail = (q->tail + 1) % (sizeof q->items/sizeof q->items[0]);
    return true;
}
#ifdef COURSE_X5_ETH
static void gyro_dma_start(void) {
    DMA2_Stream1->PAR=(uint32_t)(uintptr_t)&USART6->DR;
    DMA2_Stream1->M0AR=(uint32_t)(uintptr_t)gyro_dma_rx;
    DMA2_Stream1->NDTR=GYRO_DMA_SIZE;
    DMA2_Stream1->FCR=0;
    gyro_dma_tail=0;
    DMA2->LIFCR=GYRO_DMA_FLAGS;
    DMA2_Stream1->CR=DMA_CHANNEL_5|DMA_SxCR_MINC|DMA_SxCR_CIRC|DMA_SxCR_PL_1|
                    DMA_SxCR_HTIE|DMA_SxCR_TCIE|DMA_SxCR_TEIE|DMA_SxCR_DMEIE|DMA_SxCR_EN;
}
/* Same NVIC preemption priority for DMA and USART. The 1 ms foreground
 * service also publishes partial buffers when the UART has no idle gaps. */
static void gyro_dma_publish(void) {
    unsigned head=(GYRO_DMA_SIZE-DMA2_Stream1->NDTR)%GYRO_DMA_SIZE;
    if (head==gyro_dma_tail) return;
    uint32_t now=HAL_GetTick();
    __DMB();
    while (head!=gyro_dma_tail) {
        enqueue_rx(&gyro_rx,gyro_dma_rx[gyro_dma_tail],now);
        gyro_dma_tail=(gyro_dma_tail+1u)%GYRO_DMA_SIZE;
        ++gyro_stats.bytes;
    }
    gyro_stats.last_ms=now;
}
void DMA2_Stream1_IRQHandler(void) {
    uint32_t flags=DMA2->LISR&GYRO_DMA_FLAGS;
    DMA2->LIFCR=flags;
    if (flags&(DMA_LISR_TEIF1|DMA_LISR_DMEIF1|DMA_LISR_FEIF1)) {
        ++gyro_stats.dma_errors;
        CLEAR_BIT(DMA2_Stream1->CR,DMA_SxCR_EN);
        while (DMA2_Stream1->CR&DMA_SxCR_EN) {}
        gyro_dma_start();
    } else {
        if ((flags&(DMA_LISR_HTIF1|DMA_LISR_TCIF1))==(DMA_LISR_HTIF1|DMA_LISR_TCIF1))
            ++gyro_stats.queue_drops;
        gyro_dma_publish();
    }
}
void USART6_IRQHandler(void) {
    uint32_t status=USART6->SR;
    const uint32_t errors=USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE;
    if (!(status&(USART_SR_IDLE|errors))) return;
    (void)USART6->DR; /* Reading SR then DR clears IDLE and UART errors. */
    if (status&USART_SR_IDLE) ++gyro_stats.dma_idle;
    if (status&USART_SR_ORE) ++gyro_stats.overruns;
    if (status&(errors&~USART_SR_ORE)) ++gyro_stats.line_errors;
    gyro_dma_publish();
}
void platform_gyro_select_baud(uint32_t baud) {
    HAL_NVIC_DisableIRQ(USART6_IRQn);
    HAL_NVIC_DisableIRQ(DMA2_Stream1_IRQn);
    CLEAR_BIT(USART6->CR3,USART_CR3_DMAR);
    CLEAR_BIT(DMA2_Stream1->CR,DMA_SxCR_EN);
    while (DMA2_Stream1->CR&DMA_SxCR_EN) {}
    gyro.Instance=USART6;
    gyro.Init=(UART_InitTypeDef){baud,UART_WORDLENGTH_8B,UART_STOPBITS_1,UART_PARITY_NONE,
                               UART_MODE_TX_RX,UART_HWCONTROL_NONE,UART_OVERSAMPLING_16};
    check(HAL_UART_Init(&gyro));
    CLEAR_BIT(USART6->CR1,USART_CR1_RXNEIE);
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    __HAL_UART_CLEAR_OREFLAG(&gyro);
    gyro_rx.tail=gyro_rx.head;
    gyro_dma_start();
    HAL_NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
    HAL_NVIC_ClearPendingIRQ(USART6_IRQn);
    SET_BIT(USART6->CR3,USART_CR3_DMAR|USART_CR3_EIE);
    SET_BIT(USART6->CR1,USART_CR1_IDLEIE);
    __set_PRIMASK(mask);
    HAL_NVIC_SetPriority(USART6_IRQn,2,0);
    HAL_NVIC_SetPriority(DMA2_Stream1_IRQn,2,0);
    HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    gyro_stats.probe=0;
}
bool platform_gyro_setting(uint8_t reg,uint16_t value) {
    uint8_t packet[5]={0xff,0xaa,reg,(uint8_t)value,(uint8_t)(value>>8)};
    if (HAL_UART_Transmit(&gyro,packet,sizeof packet,20u)!=HAL_OK) return false;
    /* The device needs time to apply each write. Drain RX at high baud
       during this stationary maintenance operation. */
    uint32_t since=HAL_GetTick();
    Byte discarded;
    while (HAL_GetTick()-since<200u) (void)take(&gyro_rx,&discarded);
    return true;
}
static unsigned gyro_read_register(uint8_t reg,uint16_t *value) {
    unsigned result=0;
    Byte b;
    while (take(&gyro_rx,&b)) {}
    uint8_t query[5]={0xff,0xaa,0x27,reg,0x00};
    if (HAL_UART_Transmit(&gyro,query,sizeof query,20u)!=HAL_OK) return 0;
    uint8_t f[11]; unsigned n=0,angles=0;
    uint32_t start=HAL_GetTick();
    while (HAL_GetTick()-start<650u) {
        if (!take(&gyro_rx,&b)) continue;
        if (!n && b.value!=0x55u) continue;
        if (n==1 && b.value!=0x53u && b.value!=0x52u && b.value!=0x5fu && b.value!=0x71u) {
            n=b.value==0x55u; continue;
        }
        f[n++]=b.value;
        if (n!=sizeof f) continue;
        n=0;
        uint8_t sum=0;
        for (unsigned i=0;i<10;++i) sum+=f[i];
        if (sum!=f[10]) continue;
        if (f[1]==0x53u && ++angles>=2) result|=GYRO_HAVE_ANGLE;
        if (f[1]==0x5fu || f[1]==0x71u) {
            *value=(uint16_t)(f[2]|((uint16_t)f[3]<<8));
            result|=GYRO_HAVE_BAUD;
        }
        if ((result&GYRO_HAVE_BAUD) && (reg!=0x04u || (result&GYRO_HAVE_ANGLE))) break;
    }
    return result;
}
unsigned platform_gyro_probe(void) {
    uint16_t value=0;
    unsigned result=gyro_read_register(0x04,&value);
    if (value!=(gyro.Init.BaudRate==GYRO_RUN_BAUD ? 7u:2u)) result&=~GYRO_HAVE_BAUD;
    gyro_stats.probe=(result&GYRO_HAVE_BAUD)!=0;
    return result;
}
bool platform_gyro_read_rate(uint16_t *code) {
    return (gyro_read_register(0x03,code)&GYRO_HAVE_BAUD)!=0;
}
void platform_gyro_measure(unsigned *angle_hz,unsigned *gyro_hz) {
    wit_imu_t measured;
    wit_imu_init(&measured);
    Byte b;
    while (take(&gyro_rx,&b)) {}
    uint32_t start=HAL_GetTick();
    while (HAL_GetTick()-start<1010u) {
        if (take(&gyro_rx,&b) && b.ms-start<1000u)
            wit_imu_feed(&measured,b.value,b.ms);
    }
    *angle_hz=measured.sample.yaw_seq;
    *gyro_hz=measured.sample.gyro_seq;
}
#endif
bool platform_uart_read_byte(uint8_t *out) {
    Byte b;
    if (!take(&console_rx, &b)) return false;
    *out = b.value;
    return true;
}
void platform_uart_write(const char *s) {
    size_t len = strlen(s);
    if (len > (tx_out + sizeof tx - 1 - tx_in) % sizeof tx) return;
    while (*s) {
        tx[tx_in] = *s++;
        tx_in = (tx_in + 1) % sizeof tx;
    }
}
void platform_uart_log_optional(const char *s) {
    if ((tx_out+sizeof tx-1-tx_in)%sizeof tx >= strlen(s)+sizeof tx/2u)
        platform_uart_write(s);
}
/* Two words per verified endpoint, with the complement programmed last.
   A torn write occupies its slot but cannot supersede the previous count. */
static uint32_t progress_slot;
/* A new run nonce also distinguishes delayed UDP packets across board resets.
 * Poll on foreground ticks; PLL48CLK already clocks the F407 RNG. */
uint32_t platform_row_nonce(void) {
    __HAL_RCC_RNG_CLK_ENABLE();
    RNG->CR=RNG_CR_RNGEN;
    uint32_t sr=RNG->SR;
    if (sr&(RNG_SR_CECS|RNG_SR_SECS)) { RNG->CR=0; return 0; }
    if (!(sr&RNG_SR_DRDY)) return 0;
    uint32_t nonce=RNG->DR;
    RNG->CR=0;
    __HAL_RCC_RNG_CLK_DISABLE();
    return nonce;
}
#define PROGRESS_END 0x08100000u
/* Tagged, complemented records share the existing append-only progress
   journal. No erase is required; older firmware ignores the new tag. */
static bool load_tagged_record(uint32_t tag,uint32_t *value) {
    bool found=false;
    for (uint32_t at=0x080FC000u;at<PROGRESS_END;at+=8u) {
        const volatile uint32_t *p=(const volatile uint32_t *)at;
        if (p[0]==UINT32_MAX && p[1]==UINT32_MAX) break;
        if (p[1]==~p[0] && (p[0]>>27)==tag) { *value=p[0]; found=true; }
    }
    return found;
}
bool platform_lateral_scale_load(uint32_t *value) { return load_tagged_record(0x16u,value); }
bool platform_jog_learning_load(uint32_t *value) { return load_tagged_record(0x17u,value); }
bool platform_progress_load(uint32_t *value) {
    bool found=false;
    for (progress_slot=0x080FC000u;progress_slot<PROGRESS_END;progress_slot+=8u) {
        const volatile uint32_t *p=(const volatile uint32_t *)progress_slot;
        if (p[0]==UINT32_MAX && p[1]==UINT32_MAX) break;
        if (p[1]==~p[0] && (p[0]>>27)==0x15u) { *value=p[0]; found=true; }
    }
    return found;
}
bool platform_progress_save(uint32_t value) {
    if (!progress_slot || progress_slot>=PROGRESS_END || HAL_FLASH_Unlock()!=HAL_OK) return false;
    uint32_t at=progress_slot;
    bool ok=HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,at,value)==HAL_OK &&
            HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,at+4u,~value)==HAL_OK;
    HAL_FLASH_Lock();
    if (*(const volatile uint32_t *)at!=UINT32_MAX || *(const volatile uint32_t *)(at+4u)!=UINT32_MAX)
        progress_slot+=8u;
    return ok && *(const volatile uint32_t *)at==value && *(const volatile uint32_t *)(at+4u)==~value;
}
int main(void) {
    gyro_stats.reset_flags=RCC->CSR & 0xFE000000u;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    HAL_Init();
    clock_init();
    pins_init();
    __HAL_RCC_UART5_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();
    uart_init(&console, UART5, 115200, UART5_IRQn);
#ifdef COURSE_X5_ETH
    __HAL_RCC_DMA2_CLK_ENABLE();
    platform_gyro_select_baud(GYRO_RUN_BAUD);
#else
    uart_init(&gyro, USART6, GYRO_BAUD, USART6_IRQn);
#endif
    can_init();
#ifdef COURSE_X5_ETH
    can1_rescue_id1_baud();
#endif
    app_init();
#ifdef COURSE_X5_ETH
    pick_eth_net_init(HAL_GetTick());
#endif
    uint32_t last_tick = HAL_GetTick() - 1;
    for (;;) {
        Byte b;
        while (take(&gyro_rx, &b)) {
            uint32_t lag = HAL_GetTick() - b.ms;
            if (lag > gyro_stats.parse_lag_ms) gyro_stats.parse_lag_ms = lag;
            app_imu_byte(b.value, b.ms);
        }
        while (take(&console_rx, &b)) app_console_byte(b.value, HAL_GetTick());
        /* Drain only the frames already in the three-slot hardware FIFO.
           Frames arriving meanwhile are handled after revisiting USART6. */
        uint32_t count = HAL_CAN_GetRxFifoFillLevel(&can1, CAN_RX_FIFO0);
        uint32_t can_start = HAL_GetTick();
        for (uint32_t i=0; i<count; ++i) {
            CAN_RxHeaderTypeDef h;
            mc_frame_t f;
            if (HAL_CAN_GetRxMessage(&can1, CAN_RX_FIFO0, &h, f.data) != HAL_OK) break;
            if (h.IDE == CAN_ID_EXT && h.RTR == CAN_RTR_DATA) {
                f.id = h.ExtId;
                f.dlc = (uint8_t)h.DLC;
                app_can_rx(&f, HAL_GetTick());
            }
        }
        uint32_t now = HAL_GetTick();
        if (count && now-can_start > gyro_stats.can_ms) gyro_stats.can_ms = now-can_start;
#ifdef COURSE_X5_ETH
        app_can_poll(now);
#endif
        if (last_tick != now) {
            if (now-last_tick > gyro_stats.tick_gap_ms) gyro_stats.tick_gap_ms = now-last_tick;
            last_tick = now;
#ifdef COURSE_X5_ETH
            uint32_t irq_mask=__get_PRIMASK();
            __disable_irq();
            gyro_dma_publish();
            __set_PRIMASK(irq_mask);
#endif
            if (watch_gyro_rx) service_gyro_rx();
            uint32_t keys = GPIOF->IDR;
#ifdef COURSE_X5_ETH
            /* V6.1 5-KEY: KEY0..3 = PF9,PF8,PF7,PF6, active low. Center is NRST. */
            uint8_t mask=(uint8_t)((!(keys & GPIO_PIN_9)) | ((!(keys & GPIO_PIN_8)) << 1) |
                                   ((!(keys & GPIO_PIN_7)) << 2) | ((!(keys & GPIO_PIN_6)) << 3));
            app_course_tick(now,mask);
#else
            app_tick(now, !(keys & GPIO_PIN_9), !(keys & GPIO_PIN_8));
#endif
#ifdef COURSE_X5_ETH
            /* One PHY state transition and at most one RX descriptor per tick;
             * CAN1, IMU and the scheduled motor control have run first. */
            app_x5_eth_poll(HAL_GetTick());
#endif
        }
        if (tx_in != tx_out && (console.Instance->SR & USART_SR_TXE)) {
            console.Instance->DR = (uint8_t)tx[tx_out];
            tx_out = (tx_out + 1) % sizeof tx;
        }
    }
}
