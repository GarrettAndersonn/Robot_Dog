#include "bno085.h"

#define BNO085_RESET_LOW_TIME_MS         20U
#define BNO085_BOOT_DELAY_MS             300U
#define BNO085_I2C_TRIALS                3U
#define BNO085_I2C_TIMEOUT_MS            100U


void BNO085_HardwareReset(BNO085_HandleTypeDef *device)
{
    if (device == NULL)
    {
        return;
    }

    /*
     * Reset is active-low.
     */
    HAL_GPIO_WritePin(
        device->reset_port,
        device->reset_pin,
        GPIO_PIN_RESET
    );

    HAL_Delay(BNO085_RESET_LOW_TIME_MS);

    HAL_GPIO_WritePin(
        device->reset_port,
        device->reset_pin,
        GPIO_PIN_SET
    );

    /*
     * Allow the BNO085 firmware to boot.
     */
    HAL_Delay(BNO085_BOOT_DELAY_MS);
}


HAL_StatusTypeDef BNO085_CheckPresence(
    BNO085_HandleTypeDef *device
)
{
    if ((device == NULL) ||
        (device->hi2c == NULL))
    {
        return HAL_ERROR;
    }

    if (HAL_I2C_IsDeviceReady(
            device->hi2c,
            (uint16_t)(device->address_7bit << 1U),
            BNO085_I2C_TRIALS,
            BNO085_I2C_TIMEOUT_MS) == HAL_OK)
    {
        device->detected = true;
        return HAL_OK;
    }

    device->detected = false;
    return HAL_ERROR;
}


HAL_StatusTypeDef BNO085_Init(
    BNO085_HandleTypeDef *device,
    I2C_HandleTypeDef *hi2c,
    GPIO_TypeDef *reset_port,
    uint16_t reset_pin,
    GPIO_TypeDef *interrupt_port,
    uint16_t interrupt_pin
)
{
    if ((device == NULL) ||
        (hi2c == NULL) ||
        (reset_port == NULL) ||
        (interrupt_port == NULL))
    {
        return HAL_ERROR;
    }

    device->hi2c = hi2c;

    device->reset_port = reset_port;
    device->reset_pin = reset_pin;

    device->interrupt_port = interrupt_port;
    device->interrupt_pin = interrupt_pin;

    device->detected = false;
    device->address_7bit = BNO085_I2C_ADDRESS_DEFAULT;

    BNO085_HardwareReset(device);

    /*
     * Try the normal address first.
     */
    device->address_7bit = BNO085_I2C_ADDRESS_DEFAULT;

    if (BNO085_CheckPresence(device) == HAL_OK)
    {
        return HAL_OK;
    }

    /*
     * Try the alternate address.
     */
    device->address_7bit = BNO085_I2C_ADDRESS_ALTERNATE;

    if (BNO085_CheckPresence(device) == HAL_OK)
    {
        return HAL_OK;
    }

    device->detected = false;
    return HAL_ERROR;
}


bool BNO085_InterruptActive(
    const BNO085_HandleTypeDef *device
)
{
    if (device == NULL)
    {
        return false;
    }

    /*
     * INT is active-low.
     */
    return HAL_GPIO_ReadPin(
        device->interrupt_port,
        device->interrupt_pin
    ) == GPIO_PIN_RESET;
}


uint8_t BNO085_GetAddress(
    const BNO085_HandleTypeDef *device
)
{
    if (device == NULL)
    {
        return 0U;
    }

    return device->address_7bit;
}