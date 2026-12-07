#include "rows_laser.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_i2c.h"
#include "vl53l1x_defaults.h"
#include <string.h>

/* The mux switches the I2C connection. Stop unused sensors explicitly. */
static const uint8_t channel[NAV_SENSOR_COUNT] = {
    [NAV_FRONT]=LASER_CH_FRONT, [NAV_REAR]=LASER_CH_REAR,
    [NAV_LEFT]=LASER_CH_LEFT, [NAV_RIGHT]=LASER_CH_RIGHT
};
enum { SENSOR = 0x29 << 1, XFER_MS = 30, FRAME_TIMEOUT_MS = 500, WEAK_MAX_MS = 180 };
typedef enum {
    IDENTITY, BOOT, IDLE_SENSOR, DEFAULTS, VHV_START, VHV_READY, VHV_CLEAR,
    VHV_STOP, VHV_BOUND, VHV_TEMP, RANGE_START, RANGE_READY, RESULT, CLEAR,
    CHECK_RESET_BOOT, RESET_LOW, RESET_HIGH, DISABLE_RANGING, VERIFY_IDLE, PARKED
} SensorStep;
typedef enum { PROBE_MUX, VERIFY_OFF, CHECK_UPSTREAM, SELECT_CHANNEL, SERVICE } BusStep;
typedef struct {
    SensorStep step;
    uint32_t due, frame_start, retry_reset_after, zero_status_since;
    NavRange sample;
    uint8_t raw_status;
    bool weak;
} Sensor;
static I2C_HandleTypeDef bus;
static Sensor sensors[NAV_SENSOR_COUNT];
static BusStep op;
static unsigned active;
static uint16_t mux;
static uint8_t data[15];
static bool pending, initialized;
static uint32_t began_ms, bus_due, busy_since;
static bool busy_wait;
static uint8_t wanted_mask=(1u<<NAV_SENSOR_COUNT)-1u;
static uint16_t recovery_count[NAV_SENSOR_COUNT];
static uint8_t restart_mask;
void rows_laser_restart_channel(unsigned face) {
    if (face<NAV_SENSOR_COUNT) restart_mask|=(uint8_t)(1u<<face);
}
unsigned rows_laser_recoveries(unsigned face) {
    return face<NAV_SENSOR_COUNT ? recovery_count[face] : 0u;
}
void rows_laser_set_mask(uint8_t mask) { wanted_mask=mask & ((1u<<NAV_SENSOR_COUNT)-1u); }
uint8_t rows_laser_stopped_mask(void) {
    uint8_t stopped=0;
    for (unsigned i=0;i<NAV_SENSOR_COUNT;++i)
        if (sensors[i].step==PARKED) stopped|=(uint8_t)(1u<<i);
    return stopped;
}

void I2C2_EV_IRQHandler(void) { HAL_I2C_EV_IRQHandler(&bus); }
void I2C2_ER_IRQHandler(void) { HAL_I2C_ER_IRQHandler(&bus); }

uint8_t rows_laser_bus_lines(void) {
    return (uint8_t)(GPIOF->IDR & (GPIO_PIN_0 | GPIO_PIN_1));
}
static void bus_edge_delay(void) {
    /* At least 5 us at the core clock, independent of the control tick. */
    for (uint32_t n = SystemCoreClock / 200000u; n; --n) __NOP();
}
static bool release_bus_lines(void) {
    const uint16_t sda = GPIO_PIN_0, scl = GPIO_PIN_1;
    GPIO_InitTypeDef io = {0};
    io.Pin = sda | scl;
    io.Mode = GPIO_MODE_OUTPUT_OD;
    io.Pull = GPIO_NOPULL;
    io.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_WritePin(GPIOF, io.Pin, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOF, &io);
    bus_edge_delay();
    if (HAL_GPIO_ReadPin(GPIOF, scl) == GPIO_PIN_RESET) return false;
    if (HAL_GPIO_ReadPin(GPIOF, sda) == GPIO_PIN_RESET) {
        /* A target can be part way through transmitting a byte after reset.
           Clock it to the released ACK bit, then send STOP. */
        for (unsigned n = 0; n < 9; ++n) {
            HAL_GPIO_WritePin(GPIOF, scl, GPIO_PIN_RESET);
            bus_edge_delay();
            HAL_GPIO_WritePin(GPIOF, scl, GPIO_PIN_SET);
            bus_edge_delay();
            if (HAL_GPIO_ReadPin(GPIOF, scl) == GPIO_PIN_RESET) return false;
        }
        HAL_GPIO_WritePin(GPIOF, scl, GPIO_PIN_RESET);
        bus_edge_delay();
        HAL_GPIO_WritePin(GPIOF, sda, GPIO_PIN_RESET);
        bus_edge_delay();
        HAL_GPIO_WritePin(GPIOF, scl, GPIO_PIN_SET);
        bus_edge_delay();
        bool clock_high = HAL_GPIO_ReadPin(GPIOF, scl) == GPIO_PIN_SET;
        HAL_GPIO_WritePin(GPIOF, sda, GPIO_PIN_SET);
        bus_edge_delay();
        if (!clock_high || rows_laser_bus_lines() != 3u) return false;
    }
    io.Mode = GPIO_MODE_AF_OD;
    io.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(GPIOF, &io);
    return true;
}
static bool configure_bus(void) {
    __HAL_RCC_I2C2_FORCE_RESET();
    bool released = release_bus_lines();
    __HAL_RCC_I2C2_RELEASE_RESET();
    if (!released) return false;
    memset(&bus, 0, sizeof bus);
    bus.Instance = I2C2;
    bus.Init.ClockSpeed = 100000;
    bus.Init.DutyCycle = I2C_DUTYCYCLE_2;
    bus.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    return HAL_I2C_Init(&bus) == HAL_OK;
}

static void scan_mux(uint32_t now) {
    mux = 0x70 << 1;
    op = PROBE_MUX;
    active = 0;
    pending = busy_wait = false;
    bus_due = now;
}

void rows_laser_init(void) {
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_I2C2_CLK_ENABLE();
    initialized = configure_bus();
    HAL_NVIC_SetPriority(I2C2_EV_IRQn, 4, 0);
    HAL_NVIC_SetPriority(I2C2_ER_IRQn, 4, 0);
    HAL_NVIC_EnableIRQ(I2C2_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C2_ER_IRQn);
    scan_mux(HAL_GetTick());
}

static HAL_StatusTypeDef read_register(uint16_t reg, uint16_t count) {
    return HAL_I2C_Mem_Read_IT(&bus, SENSOR, reg, I2C_MEMADD_SIZE_16BIT, data, count);
}
static HAL_StatusTypeDef write_register(uint16_t reg, uint8_t value) {
    data[0] = value;
    return HAL_I2C_Mem_Write_IT(&bus, SENSOR, reg, I2C_MEMADD_SIZE_16BIT, data, 1);
}

static HAL_StatusTypeDef submit(void) {
    switch (op) {
    case PROBE_MUX:
    case SELECT_CHANNEL:
        data[0] = op == PROBE_MUX ? 0 : (uint8_t)(1u << channel[active]);
        return HAL_I2C_Master_Transmit_IT(&bus, mux, data, 1);
    case VERIFY_OFF: return HAL_I2C_Master_Receive_IT(&bus, mux, data, 1);
    case CHECK_UPSTREAM: return read_register(0x10f, 2);
    case SERVICE: break;
    }
    switch (sensors[active].step) {
    case IDENTITY: return read_register(0x10f, 2);
    case BOOT:
    case CHECK_RESET_BOOT: return read_register(0xe5, 1);
    case RESET_LOW: return write_register(0x0000,0);
    case RESET_HIGH: return write_register(0x0000,1);
    case IDLE_SENSOR:
    case DISABLE_RANGING:
    case VHV_STOP: return write_register(0x87, 0);
    case VERIFY_IDLE: return read_register(0x87, 1);
    case PARKED: break;
    case DEFAULTS:
        /* Consecutive ST configuration registers 0x2D..0x87. The HAL writes
           bytes from flash and leaves this table unmodified. */
        return HAL_I2C_Mem_Write_IT(&bus, SENSOR, 0x2d, I2C_MEMADD_SIZE_16BIT,
                                    (uint8_t *)tof_defaults, (uint16_t)sizeof tof_defaults);
    case VHV_START:
    case RANGE_START: return write_register(0x87, 0x40);
    case VHV_READY:
    case RANGE_READY: return read_register(0x31, 1);
    case VHV_CLEAR:
    case CLEAR: return write_register(0x86, 1);
    case VHV_BOUND: return write_register(0x08, 9);
    case VHV_TEMP: return write_register(0x0b, 0);
    case RESULT: return read_register(0x89, sizeof data);
    }
    return HAL_ERROR;
}

static void next_sensor(uint32_t now, uint32_t delay_ms) {
    sensors[active].due = now + delay_ms;
    active = (active + 1u) % NAV_SENSOR_COUNT;
    op = SELECT_CHANNEL;
}
static void lost_sensor(uint32_t now) {
    Sensor *s = &sensors[active];
    s->sample = (NavRange){0};
    s->weak = false;
    s->zero_status_since = 0;
    s->step = IDENTITY;
    next_sensor(now, 250);
}
static void next_mux_address(uint32_t now) {
    op = PROBE_MUX;
    mux += 2;
    if (mux > (0x77 << 1)) {
        mux = 0x70 << 1;
        bus_due = now + 250;
    }
}

static void complete(uint32_t now, uint32_t error) {
    if (op == CHECK_UPSTREAM) {
        /* With all outputs off, only an address NACK proves that the shared
           sensor address is not also populated upstream. */
        if (error == HAL_I2C_ERROR_AF) op = SELECT_CHANNEL;
        else next_mux_address(now);
        return;
    }
    if (error) {
        if (op == SERVICE) lost_sensor(now);
        else if (op == SELECT_CHANNEL) { scan_mux(now); bus_due = now + 12; }
        else next_mux_address(now);
        return;
    }
    switch (op) {
    case PROBE_MUX: op = VERIFY_OFF; return;
    case VERIFY_OFF:
        if (data[0] == 0) op = CHECK_UPSTREAM;
        else next_mux_address(now);
        return;
    case SELECT_CHANNEL: op = SERVICE; return;
    default: break;
    }
    Sensor *s = &sensors[active];
    switch (s->step) {
    case DISABLE_RANGING: s->step=VERIFY_IDLE; return;
    case VERIFY_IDLE:
        s->step=data[0]==0 ? PARKED : DISABLE_RANGING;
        next_sensor(now, data[0]==0 ? 0 : 10);
        return;
    case IDENTITY:
        if (data[0]==0xea && data[1]==0xaa &&
            (!s->retry_reset_after || (int32_t)(now-s->retry_reset_after)>=0)) {
            s->step=CHECK_RESET_BOOT;
            return;
        }
        if (data[0] != 0xea || data[1] != 0xcc) { lost_sensor(now); return; }
        break;
    case CHECK_RESET_BOOT:
        if (data[0]!=0x02) { lost_sensor(now); return; }
        s->retry_reset_after=now+2000u;
        s->step=RESET_LOW;
        return;
    case RESET_LOW:
        s->step=RESET_HIGH;
        next_sensor(now,2);
        return;
    case RESET_HIGH:
        ++recovery_count[active];
        s->step=IDENTITY;
        next_sensor(now,5);
        return;
    case BOOT:
        if (!(data[0] & 1u)) { next_sensor(now, 10); return; }
        break;
    case VHV_START:
    case RANGE_START:
        s->frame_start = now;
        break;
    case VHV_READY:
    case RANGE_READY:
        /* Register 0x30 bit 4 is cleared by our defaults: active high. */
        if (!(data[0] & 1u)) {
            if (now - s->frame_start > FRAME_TIMEOUT_MS) lost_sensor(now);
            else next_sensor(now, 4);
            return;
        }
        break;
    case RESULT: {
        unsigned raw = data[0] & 0x1fu;
        unsigned mm = (unsigned)data[13] * 256u + data[14];
        bool valid = raw == 9 && mm > 0 && mm <= 4000;
        /* When a latched frame has waited unusually long to be serviced,
           keep the older time. A paused poller must not manufacture freshness. */
        uint32_t stamp = now - s->frame_start <= WEAK_MAX_MS ? now : s->frame_start;
        s->sample.kind = valid ? NAV_HIT : NAV_UNKNOWN;
        s->sample.mm = valid ? (float)mm : 0.f;
        s->sample.stamp_ms = stamp;
        s->raw_status = (uint8_t)raw;
        s->weak = raw == 4;  /* ULD status 2 = insufficient signal */
        if (raw!=0u) s->zero_status_since=0;
        else if (!s->zero_status_since) s->zero_status_since=now;
        else if (now-s->zero_status_since>=500u &&
                 (!s->retry_reset_after || (int32_t)(now-s->retry_reset_after)>=0)) {
            /* Observed after repeated transfers with a fresh raw=0 instead
               of a range result. Never treat a weak/out-of-range echo as a fault. */
            s->sample=(NavRange){0};
            s->zero_status_since=0;
            s->retry_reset_after=now+2000u;
            s->step=RESET_LOW;
            return;
        }
        break;
    }
    case CLEAR:
        s->frame_start = now;
        s->step = RANGE_READY;
        next_sensor(now, 4);
        return;
    default: break;
    }
    s->step = (SensorStep)(s->step + 1);
}

static void reset_bus(uint32_t now) {
    /* Resetting the controller and deselecting the multiplexer does not
       reset the sensors. Only an interrupted sensor-register transaction
       has ambiguous completion. Other windows keep their original stamps
       and ranging state while the mux is re-identified. */
    if (op==SERVICE) {
        sensors[active].step=IDENTITY;
        sensors[active].due=now;
    }
    HAL_NVIC_DisableIRQ(I2C2_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C2_ER_IRQn);
    initialized = configure_bus();
    HAL_NVIC_ClearPendingIRQ(I2C2_EV_IRQn);
    HAL_NVIC_ClearPendingIRQ(I2C2_ER_IRQn);
    HAL_NVIC_EnableIRQ(I2C2_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C2_ER_IRQn);
    scan_mux(now);
    bus_due = now + (initialized ? 12u : 100u);
}

LaserProbe rows_laser_probe(bool restart_unbooted) {
    LaserProbe probe = {0};
    HAL_NVIC_DisableIRQ(I2C2_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C2_ER_IRQn);
    /* Reclaim the I2C peripheral and release any interrupted transfer. */
    initialized = configure_bus();
    if (initialized) {
        for (uint16_t address = 0x70; address <= 0x77; ++address) {
            uint8_t off = 0, control = 0xff;
            if (HAL_I2C_Master_Transmit(&bus, address << 1, &off, 1, 12) != HAL_OK ||
                HAL_I2C_Master_Receive(&bus, address << 1, &control, 1, 12) != HAL_OK ||
                control != 0) continue;
            probe.mux_address = (uint8_t)address;
            for (unsigned ch = 0; ch < 8; ++ch) {
                uint8_t bit = (uint8_t)(1u << ch), id[2] = {0};
                if (HAL_I2C_Master_Transmit(&bus, address << 1, &bit, 1, 12) != HAL_OK ||
                    HAL_I2C_Master_Receive(&bus, address << 1, &control, 1, 12) != HAL_OK ||
                    control != bit) continue;
                probe.selected |= bit;
                if (HAL_I2C_IsDeviceReady(&bus, SENSOR, 1, 12) != HAL_OK) continue;
                probe.acknowledged |= bit;
                if (HAL_I2C_Mem_Read(&bus, SENSOR, 0x010f, I2C_MEMADD_SIZE_16BIT,
                                     id, sizeof id, 12) == HAL_OK) {
                    probe.read_ok |= bit;
                    probe.id[ch] = ((uint16_t)id[0] << 8) | id[1];
                    if (probe.id[ch] == 0xeacc) probe.identified |= bit;
                }
                if (HAL_I2C_Mem_Read(&bus, SENSOR, 0x00e5, I2C_MEMADD_SIZE_16BIT,
                                     &probe.boot[ch], 1, 12) != HAL_OK) probe.boot[ch] = 0xff;
                /* All four installed modules previously produced VL53L1X frames.
                   Restart only the observed unbooted signature, on wired ports. */
                if (restart_unbooted && (ch==0 || ch==3 || ch==4 || ch==7) &&
                    probe.id[ch]==0xeaaa && probe.boot[ch]==0x02) {
                    uint8_t reset=0;
                    if (HAL_I2C_Mem_Write(&bus,SENSOR,0,I2C_MEMADD_SIZE_16BIT,&reset,1,12)==HAL_OK) {
                        HAL_Delay(2);
                        reset=1;
                        if (HAL_I2C_Mem_Write(&bus,SENSOR,0,I2C_MEMADD_SIZE_16BIT,&reset,1,12)==HAL_OK)
                            probe.reset_sent |= bit;
                        HAL_Delay(5);
                    }
                }
            }
            HAL_I2C_Master_Transmit(&bus, address << 1, &off, 1, 12);
            break;
        }
    }
    /* A diagnostic probe can explicitly power-cycle individual sensors. */
    for (unsigned i=0;i<NAV_SENSOR_COUNT;++i) {
        if (probe.reset_sent & (1u<<channel[i])) sensors[i]=(Sensor){0};
    }
    reset_bus(HAL_GetTick());
    return probe;
}

static void service_bus(uint32_t now) {
    if ((int32_t)(now - bus_due) < 0) return;
    if (!initialized) { reset_bus(now); return; }
    if (pending) {
        if (HAL_I2C_GetState(&bus) != HAL_I2C_STATE_READY) {
            if (now - began_ms >= XFER_MS) reset_bus(now);
            return;
        }
        pending = false;
        complete(now, HAL_I2C_GetError(&bus));
        if ((int32_t)(now - bus_due) < 0) return;
    }
    if (op == SELECT_CHANNEL) {
        unsigned n = 0;
        while (n < NAV_SENSOR_COUNT && ((int32_t)(now - sensors[active].due) < 0 ||
               (!(wanted_mask & (1u<<active)) && sensors[active].step==PARKED))) {
            active = (active + 1u) % NAV_SENSOR_COUNT;
            ++n;
        }
        if (n == NAV_SENSOR_COUNT) return;
    }
    /* Apply a mask change between transactions, after processing the old
       completion so an in-flight result cannot be mistaken for a stop ACK. */
    if (op==SERVICE) {
        Sensor *s=&sensors[active];
        if ((restart_mask & (1u<<active)) && (wanted_mask & (1u<<active)) &&
            s->step>=RANGE_READY && s->step<=CLEAR) {
            restart_mask&=(uint8_t)~(1u<<active);
            s->sample=(NavRange){0}; s->weak=false; s->zero_status_since=0;
            s->retry_reset_after=now+2000u; s->step=RESET_LOW;
        }
        if (!(wanted_mask & (1u<<active)) || s->step==IDENTITY) restart_mask&=(uint8_t)~(1u<<active);
        if (!(wanted_mask & (1u<<active)) && s->step==PARKED) { next_sensor(now,0); return; }
        if (!(wanted_mask & (1u<<active)) && s->step<DISABLE_RANGING && s->step!=RESET_HIGH) {
            s->sample=(NavRange){0}; s->weak=false; s->step=DISABLE_RANGING;
        } else if ((wanted_mask & (1u<<active)) && s->step>=DISABLE_RANGING) s->step=IDENTITY;
    }
    /* HAL's IT entry points still spin on BUSY before starting. Check it here
       so a cable fault cannot hold the chassis control tick in that loop. */
    if (__HAL_I2C_GET_FLAG(&bus, I2C_FLAG_BUSY)) {
        if (!busy_wait) { busy_wait = true; busy_since = now; }
        else if (now - busy_since >= XFER_MS) reset_bus(now);
        return;
    }
    busy_wait = false;
    if (submit() != HAL_OK) { reset_bus(now); return; }
    began_ms = now;
    pending = true;
}
static uint32_t peak_poll_ms;
void rows_laser_poll(uint32_t now) {
    uint32_t start = HAL_GetTick();
    service_bus(now);
    uint32_t elapsed = HAL_GetTick()-start;
    if (elapsed>peak_poll_ms) peak_poll_ms=elapsed;
}
uint32_t rows_laser_take_peak_ms(void) {
    uint32_t peak = peak_poll_ms;
    peak_poll_ms = 0;
    return peak;
}

void rows_laser_snapshot(NavRange ranges[NAV_SENSOR_COUNT]) {
    for (unsigned i = 0; i < NAV_SENSOR_COUNT; ++i)
        ranges[i] = wanted_mask & (1u<<i) ? sensors[i].sample : (NavRange){0};
}
int rows_laser_raw_status(unsigned face) {
    if (face>=NAV_SENSOR_COUNT || !(wanted_mask & (1u<<face)) || !sensors[face].sample.stamp_ms) return -1;
    return sensors[face].raw_status;
}
uint8_t rows_laser_weak_mask(void) {
    uint8_t mask = 0;
    uint32_t now = HAL_GetTick();
    for (unsigned i = 0; i < NAV_SENSOR_COUNT; ++i) {
        if (sensors[i].weak && now - sensors[i].sample.stamp_ms <= WEAK_MAX_MS)
            mask |= (uint8_t)(1u << i);
    }
    return mask;
}
