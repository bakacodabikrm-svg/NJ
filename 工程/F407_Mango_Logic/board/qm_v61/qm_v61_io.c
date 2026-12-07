#include "qm_v61_io.h"
#include "main.h"  /* Port and pin labels generated from Mango_QM_V61.ioc. */

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t address7;
} TofChannel;

static const TofChannel tof[NAV_SENSOR_COUNT] = {
    [NAV_FRONT] = {TOF_FRONT_XSHUT_GPIO_Port, TOF_FRONT_XSHUT_Pin, 0x30},
    [NAV_REAR]  = {TOF_REAR_XSHUT_GPIO_Port,  TOF_REAR_XSHUT_Pin,  0x31},
    [NAV_LEFT]  = {TOF_LEFT_XSHUT_GPIO_Port,  TOF_LEFT_XSHUT_Pin,  0x32},
    [NAV_RIGHT] = {TOF_RIGHT_XSHUT_GPIO_Port, TOF_RIGHT_XSHUT_Pin, 0x33}
};

void qm_v61_tof_enable(unsigned direction, bool enabled)
{
    if (direction < NAV_SENSOR_COUNT) {
        /* With open-drain mode, SET releases XSHUT to the module's own pull-up. */
        HAL_GPIO_WritePin(tof[direction].port, tof[direction].pin,
                          enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

uint8_t qm_v61_tof_address7(unsigned direction)
{
    return direction < NAV_SENSOR_COUNT ? tof[direction].address7 : 0;
}

static bool low(GPIO_TypeDef *port, uint16_t pin)
{
    return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET;
}

void qm_v61_read_inputs(QmV61Inputs *inputs)
{
    inputs->start             = low(KEY_START_GPIO_Port, KEY_START_Pin);
    inputs->mark_x[ARM_LEFT]  = low(KEY_X_LEFT_GPIO_Port, KEY_X_LEFT_Pin);
    inputs->mark_x[ARM_RIGHT] = low(KEY_X_RIGHT_GPIO_Port, KEY_X_RIGHT_Pin);
    inputs->z_lower[ARM_LEFT] = low(LIMIT_LEFT_LOWER_GPIO_Port, LIMIT_LEFT_LOWER_Pin);
    inputs->z_upper[ARM_LEFT] = low(LIMIT_LEFT_UPPER_GPIO_Port, LIMIT_LEFT_UPPER_Pin);
    inputs->z_lower[ARM_RIGHT] = low(LIMIT_RIGHT_LOWER_GPIO_Port, LIMIT_RIGHT_LOWER_Pin);
    inputs->z_upper[ARM_RIGHT] = low(LIMIT_RIGHT_UPPER_GPIO_Port, LIMIT_RIGHT_UPPER_Pin);
}

