#ifndef INC_PCA9685_H_
#define INC_PCA9685_H_

#include "stm32f7xx_hal.h"
#include <stdint.h>

/*
 * Default PCA9685 7-bit I2C address is 0x40.
 * STM32 HAL requires the address shifted left by one bit.
 */
#define PCA9685_I2C_ADDRESS    (0x40U << 1)

/* Public driver functions */
HAL_StatusTypeDef PCA9685_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef PCA9685_SetPWMFrequency(float frequency_hz);

HAL_StatusTypeDef PCA9685_SetPWM(
    uint8_t channel,
    uint16_t on_count,
    uint16_t off_count
);

HAL_StatusTypeDef PCA9685_SetServoPulseUS(
    uint8_t channel,
    uint16_t pulse_us
);

HAL_StatusTypeDef PCA9685_DisableChannel(uint8_t channel);

#endif /* INC_PCA9685_H_ */
