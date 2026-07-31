#ifndef INC_BNO085_H_
#define INC_BNO085_H_

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * BNO085 default I2C addresses.
 *
 * STM32 HAL expects the 7-bit address shifted left by one bit.
 */
#define BNO085_I2C_ADDRESS_DEFAULT       0x4AU
#define BNO085_I2C_ADDRESS_ALTERNATE     0x4BU

typedef struct
{
    I2C_HandleTypeDef *hi2c;

    GPIO_TypeDef *reset_port;
    uint16_t reset_pin;

    GPIO_TypeDef *interrupt_port;
    uint16_t interrupt_pin;

    uint8_t address_7bit;
    bool detected;
} BNO085_HandleTypeDef;

/*
 * Initialize the software handle and search for the BNO085 at
 * addresses 0x4A and 0x4B.
 */
HAL_StatusTypeDef BNO085_Init(
    BNO085_HandleTypeDef *device,
    I2C_HandleTypeDef *hi2c,
    GPIO_TypeDef *reset_port,
    uint16_t reset_pin,
    GPIO_TypeDef *interrupt_port,
    uint16_t interrupt_pin
);

/*
 * Perform an active-low hardware reset.
 */
void BNO085_HardwareReset(BNO085_HandleTypeDef *device);

/*
 * Check whether the sensor responds on its detected I2C address.
 */
HAL_StatusTypeDef BNO085_CheckPresence(
    BNO085_HandleTypeDef *device
);

/*
 * Return true when INT is active.
 *
 * BNO085 INT is active-low.
 */
bool BNO085_InterruptActive(
    const BNO085_HandleTypeDef *device
);

/*
 * Return the detected 7-bit I2C address.
 */
uint8_t BNO085_GetAddress(
    const BNO085_HandleTypeDef *device
);

#endif /* INC_BNO085_H_ */