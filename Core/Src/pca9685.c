#include "pca9685.h"

/* PCA9685 register addresses */
#define PCA9685_REG_MODE1          0x00U
#define PCA9685_REG_MODE2          0x01U
#define PCA9685_REG_LED0_ON_L      0x06U
#define PCA9685_REG_PRESCALE       0xFEU

/* MODE1 bits */
#define PCA9685_MODE1_RESTART      0x80U
#define PCA9685_MODE1_AI           0x20U
#define PCA9685_MODE1_SLEEP        0x10U

/* MODE2 bits */
#define PCA9685_MODE2_OUTDRV       0x04U

/* Internal copy of the I2C handle */
static I2C_HandleTypeDef *pca9685_i2c = NULL;


static HAL_StatusTypeDef PCA9685_WriteRegister(
    uint8_t register_address,
    uint8_t value
)
{
    if (pca9685_i2c == NULL)
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Write(
        pca9685_i2c,
        PCA9685_I2C_ADDRESS,
        register_address,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1U,
        HAL_MAX_DELAY
    );
}


static HAL_StatusTypeDef PCA9685_ReadRegister(
    uint8_t register_address,
    uint8_t *value
)
{
    if ((pca9685_i2c == NULL) || (value == NULL))
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Read(
        pca9685_i2c,
        PCA9685_I2C_ADDRESS,
        register_address,
        I2C_MEMADD_SIZE_8BIT,
        value,
        1U,
        HAL_MAX_DELAY
    );
}


HAL_StatusTypeDef PCA9685_Init(I2C_HandleTypeDef *hi2c)
{
    HAL_StatusTypeDef status;

    if (hi2c == NULL)
    {
        return HAL_ERROR;
    }

    pca9685_i2c = hi2c;

    /*
     * Enable register auto-increment.
     * Keep the device awake.
     */
    status = PCA9685_WriteRegister(
        PCA9685_REG_MODE1,
        PCA9685_MODE1_AI
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Use totem-pole output drivers.
     */
    status = PCA9685_WriteRegister(
        PCA9685_REG_MODE2,
        PCA9685_MODE2_OUTDRV
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(10U);

    return HAL_OK;
}


HAL_StatusTypeDef PCA9685_SetPWMFrequency(float frequency_hz)
{
    HAL_StatusTypeDef status;
    uint8_t old_mode;
    uint8_t sleep_mode;
    uint8_t prescale;
    float prescale_calculation;

    if ((pca9685_i2c == NULL) ||
        (frequency_hz < 24.0f) ||
        (frequency_hz > 1526.0f))
    {
        return HAL_ERROR;
    }

    /*
     * PCA9685 prescale equation:
     *
     * prescale =
     * (25,000,000 / (4096 x frequency)) - 1
     */
    prescale_calculation =
        (25000000.0f / (4096.0f * frequency_hz)) - 1.0f;

    prescale = (uint8_t)(prescale_calculation + 0.5f);

    status = PCA9685_ReadRegister(
        PCA9685_REG_MODE1,
        &old_mode
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * The PCA9685 must be placed in sleep mode before
     * changing the prescale register.
     */
    sleep_mode =
        (uint8_t)((old_mode &
        (uint8_t)(~PCA9685_MODE1_RESTART)) |
        PCA9685_MODE1_SLEEP);

    status = PCA9685_WriteRegister(
        PCA9685_REG_MODE1,
        sleep_mode
    );

    if (status != HAL_OK)
    {
        return status;
    }

    status = PCA9685_WriteRegister(
        PCA9685_REG_PRESCALE,
        prescale
    );

    if (status != HAL_OK)
    {
        return status;
    }

    status = PCA9685_WriteRegister(
        PCA9685_REG_MODE1,
        old_mode
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(5U);

    status = PCA9685_WriteRegister(
        PCA9685_REG_MODE1,
        (uint8_t)(old_mode |
                  PCA9685_MODE1_RESTART |
                  PCA9685_MODE1_AI)
    );

    return status;
}


HAL_StatusTypeDef PCA9685_SetPWM(
    uint8_t channel,
    uint16_t on_count,
    uint16_t off_count
)
{
    uint8_t register_address;
    uint8_t data[4];

    if ((pca9685_i2c == NULL) ||
        (channel > 15U) ||
        (on_count > 4095U) ||
        (off_count > 4095U))
    {
        return HAL_ERROR;
    }

    register_address =
        (uint8_t)(PCA9685_REG_LED0_ON_L +
                  (4U * channel));

    data[0] = (uint8_t)(on_count & 0xFFU);
    data[1] = (uint8_t)((on_count >> 8U) & 0x0FU);
    data[2] = (uint8_t)(off_count & 0xFFU);
    data[3] = (uint8_t)((off_count >> 8U) & 0x0FU);

    return HAL_I2C_Mem_Write(
        pca9685_i2c,
        PCA9685_I2C_ADDRESS,
        register_address,
        I2C_MEMADD_SIZE_8BIT,
        data,
        4U,
        HAL_MAX_DELAY
    );
}


HAL_StatusTypeDef PCA9685_SetServoPulseUS(
    uint8_t channel,
    uint16_t pulse_us
)
{
    uint32_t off_count;

    /*
     * We currently use a 50 Hz servo frequency.
     * One PWM period is therefore 20,000 microseconds.
     */
    if ((channel > 15U) ||
        (pulse_us < 500U) ||
        (pulse_us > 2500U))
    {
        return HAL_ERROR;
    }

    off_count =
        ((uint32_t)pulse_us * 4096U) / 20000U;

    if (off_count > 4095U)
    {
        off_count = 4095U;
    }

    return PCA9685_SetPWM(
        channel,
        0U,
        (uint16_t)off_count
    );
}


HAL_StatusTypeDef PCA9685_DisableChannel(uint8_t channel)
{
    uint8_t register_address;
    uint8_t data[4];

    if ((pca9685_i2c == NULL) ||
        (channel > 15U))
    {
        return HAL_ERROR;
    }

    register_address =
        (uint8_t)(PCA9685_REG_LED0_ON_L +
                  (4U * channel));

    /*
     * Bit 4 of LEDn_OFF_H is the FULL-OFF bit.
     */
    data[0] = 0x00U;
    data[1] = 0x00U;
    data[2] = 0x00U;
    data[3] = 0x10U;

    return HAL_I2C_Mem_Write(
        pca9685_i2c,
        PCA9685_I2C_ADDRESS,
        register_address,
        I2C_MEMADD_SIZE_8BIT,
        data,
        4U,
        HAL_MAX_DELAY
    );
}
