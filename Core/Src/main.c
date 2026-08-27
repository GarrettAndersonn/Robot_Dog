/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "string.h"
#include <math.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include "pca9685.h"
#include "robot_config.h"
#include "robot_pose.h"
#include "robot_gait.h"
#include "bno085.h"
/* USER CODE END Includes */
/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/*
 * PCA9685 servo channel currently being tested.
 *
 * 0  = Rear-right hip
 * 1  = Rear-right upper joint
 * 2  = Rear-right knee
 *
 * 4  = Rear-left hip
 * 5  = Rear-left upper joint
 * 6  = Rear-left knee
 *
 * 8  = Front-right hip
 * 9  = Front-right upper joint
 * 10 = Front-right knee
 *
 * 12 = Front-left hip
 * 13 = Front-left upper joint
 * 14 = Front-left knee
 */
#define TEST_SERVO_CHANNEL    12U
/* ================================================================
 * External device GPIO assignments
 * ================================================================ */

/*
 * PCA9685 OE is active-low.
 *
 * HIGH = all PWM outputs disabled
 * LOW  = PWM outputs enabled
 */
#define PCA9685_OE_GPIO_PORT        GPIOB
#define PCA9685_OE_GPIO_PIN         GPIO_PIN_3

/*
 * BNO085 interrupt is active-low.
 */
#define BNO085_INT_GPIO_PORT        GPIOB
#define BNO085_INT_GPIO_PIN         GPIO_PIN_4

/*
 * BNO085 hardware reset is active-low.
 */
#define BNO085_RST_GPIO_PORT        GPIOB
#define BNO085_RST_GPIO_PIN         GPIO_PIN_5
/* USER CODE END PD */
/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
#if defined ( __ICCARM__ ) /*!< IAR Compiler */
#pragma location=0x2007c000
ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
#pragma location=0x2007c0a0
ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

#elif defined ( __CC_ARM )  /* MDK ARM Compiler */

__attribute__((at(0x2007c000))) ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
__attribute__((at(0x2007c0a0))) ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

#elif defined ( __GNUC__ ) /* GNU Compiler */

ETH_DMADescTypeDef DMARxDscrTab[ETH_RX_DESC_CNT] __attribute__((section(".RxDecripSection"))); /* Ethernet Rx DMA Descriptors */
ETH_DMADescTypeDef DMATxDscrTab[ETH_TX_DESC_CNT] __attribute__((section(".TxDecripSection")));   /* Ethernet Tx DMA Descriptors */
#endif

ETH_TxPacketConfig TxConfig;

ETH_HandleTypeDef heth;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* USER CODE BEGIN PV */
static BNO085_HandleTypeDef hbno085;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_ETH_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
static void PCA9685_OutputsDisable(void);
static void PCA9685_OutputsEnable(void);
static void Print_BNO085_Status(void);
static void UART_Print(const char *message);
static void I2C_Scan(void);
static void Process_Serial_Command(void);
static void Print_Servo_Map(void);
static void Print_Help(void);
static void Print_Robot_Status(void);
static void String_ToLower(char *text);
static HAL_StatusTypeDef Move_Servo_Tracked_Smooth(
    uint8_t channel,
    uint16_t target_us,
    uint16_t step_us,
    uint32_t step_delay_ms
);

/* USER CODE END PFP */
/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void UART_Print(const char *message)
{
    if (message == NULL)
    {
        return;
    }

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)message,
        (uint16_t)strlen(message),
        HAL_MAX_DELAY
    );
}

static void PCA9685_OutputsDisable(void)
{
    /*
     * OE is active-low, so HIGH disables all PWM outputs.
     */
    HAL_GPIO_WritePin(
        PCA9685_OE_GPIO_PORT,
        PCA9685_OE_GPIO_PIN,
        GPIO_PIN_SET
    );
}


static void PCA9685_OutputsEnable(void)
{
    /*
     * OE is active-low, so LOW enables all PWM outputs.
     */
    HAL_GPIO_WritePin(
        PCA9685_OE_GPIO_PORT,
        PCA9685_OE_GPIO_PIN,
        GPIO_PIN_RESET
    );
}


static void Print_BNO085_Status(void)
{
    char message[96];

    UART_Print("\r\n");
    UART_Print("========================================\r\n");
    UART_Print("BNO085 Status\r\n");
    UART_Print("========================================\r\n");

    if (hbno085.detected)
    {
        snprintf(
            message,
            sizeof(message),
            "Detected: YES\r\n"
            "I2C address: 0x%02X\r\n",
            BNO085_GetAddress(&hbno085)
        );

        UART_Print(message);
    }
    else
    {
        UART_Print("Detected: NO\r\n");
    }

    if (BNO085_InterruptActive(&hbno085))
    {
        UART_Print("INT pin: LOW / ACTIVE\r\n");
    }
    else
    {
        UART_Print("INT pin: HIGH / INACTIVE\r\n");
    }

    if (HAL_GPIO_ReadPin(
            BNO085_RST_GPIO_PORT,
            BNO085_RST_GPIO_PIN) == GPIO_PIN_SET)
    {
        UART_Print("RST pin: HIGH / SENSOR RELEASED\r\n");
    }
    else
    {
        UART_Print("RST pin: LOW / SENSOR HELD IN RESET\r\n");
    }

    UART_Print("========================================\r\n");
    UART_Print("\r\n");
}

static void I2C_Scan(void)
{
    char message[80];
    uint8_t devices_found = 0U;

    UART_Print("\r\n");
    UART_Print("========================================\r\n");
    UART_Print("Robot Dog I2C Scanner\r\n");
    UART_Print("========================================\r\n");

    for (uint8_t address = 1U; address < 127U; address++)
    {
        if (HAL_I2C_IsDeviceReady(
                &hi2c1,
                (uint16_t)(address << 1U),
                3U,
                20U) == HAL_OK)
        {
            snprintf(
                message,
                sizeof(message),
                "Device found at address 0x%02X\r\n",
                address
            );

            UART_Print(message);
            devices_found++;
        }
    }

    snprintf(
        message,
        sizeof(message),
        "Scan complete. Devices found: %u\r\n",
        devices_found
    );

    UART_Print(message);
    UART_Print("========================================\r\n");
}


static void Print_Servo_Map(void)
{
    UART_Print("\r\nServo channel map:\r\n");
    UART_Print("  0  = Rear-right hip\r\n");
    UART_Print("  1  = Rear-right upper joint\r\n");
    UART_Print("  2  = Rear-right knee\r\n");
    UART_Print("  4  = Rear-left hip\r\n");
    UART_Print("  5  = Rear-left upper joint\r\n");
    UART_Print("  6  = Rear-left knee\r\n");
    UART_Print("  8  = Front-right hip\r\n");
    UART_Print("  9  = Front-right upper joint\r\n");
    UART_Print(" 10  = Front-right knee\r\n");
    UART_Print(" 12  = Front-left hip\r\n");
    UART_Print(" 13  = Front-left upper joint\r\n");
    UART_Print(" 14  = Front-left knee\r\n\r\n");
}


static void Print_Help(void)
{
    char message[96];

    UART_Print("\r\n========================================\r\n");
    UART_Print("Robot Dog Commands\r\n");
    UART_Print("========================================\r\n");
    UART_Print("stand             - Move to standing pose\r\n");
    UART_Print("ready             - Move to medium crouch\r\n");
    UART_Print("deep              - Move to deep crouch\r\n");
    UART_Print("center            - Return to centered ready pose\r\n");
    UART_Print("left              - Shift body weight left\r\n");
    UART_Print("right             - Shift body weight right\r\n");
    UART_Print("forward           - Shift body weight forward\r\n");
    UART_Print("back              - Shift body weight backward\r\n");
    UART_Print("lift_fr           - Lift the front-right foot\r\n");
    UART_Print("generic_lift_fr   - Test generic FR leg lift\r\n");
    UART_Print("generic_swing_fr  - Test generic FR forward swing\r\n");
    UART_Print("generic_place_fr  - Test generic FR forward placement\r\n");
    UART_Print("generic_lift_fl   - Test mirrored FL leg lift\r\n");
    UART_Print("generic_swing_fl  - Test mirrored FL forward swing\r\n");
    UART_Print("generic_place_fl  - Test mirrored FL forward placement\r\n");
    UART_Print("test_lift_fl      - Shift right then lift FL\r\n");
    UART_Print("test_swing_fl     - Shift right lift and swing FL\r\n");
    UART_Print("test_step_fl      - Execute provisional complete FL step\r\n");
    UART_Print("test_lift_rr      - Shift left then lift RR\r\n");
    UART_Print("test_swing_rr     - Support lift and swing RR forward\r\n");
    UART_Print("test_step_rr      - Execute complete verified RR step\r\n");
    UART_Print("test_lift_rl      - Establish support and lift RL\r\n");
    UART_Print("test_step_rl      - Execute complete verified RL step\r\n");
    UART_Print("swing_fr_low      - Move lifted FR foot to low test\r\n");
    UART_Print("swing_fr_high     - Move lifted FR foot to high test\r\n");
    UART_Print("swing_fr_forward  - Swing lifted FR foot forward\r\n");
    UART_Print("place_fr          - Place FR foot at normal position\r\n");
    UART_Print("place_fr_forward  - Place FR foot at forward position\r\n");
    UART_Print("step_fr           - Execute calibrated FR step\r\n");
    UART_Print("step_fr_low       - Test low-value planted FR step\r\n");
    UART_Print("step_fr_high      - Test high-value planted FR step\r\n");
    UART_Print("recover_fr        - Recover FR foot to ready position\r\n");
    UART_Print("imu_status        - Show BNO085 status\r\n");
    UART_Print("imu_reset         - Hardware reset the BNO085\r\n");
    UART_Print("servos_off        - Disable PCA9685 outputs\r\n");
    UART_Print("servos_on         - Enable PCA9685 outputs\r\n");
    UART_Print("status            - Print tracked servo positions\r\n");
    UART_Print("map               - Print servo channel map\r\n");
    UART_Print("help              - Print this command list\r\n");
    UART_Print("\r\nManual command: channel pulse_us\r\n");
    UART_Print("Example: 6 1750\r\n");

    snprintf(
        message,
        sizeof(message),
        "Accepted pulse range: %u through %u us\r\n",
        ROBOT_SERVO_MIN_US,
        ROBOT_SERVO_MAX_US
    );
    UART_Print(message);
    UART_Print("========================================\r\n\r\n");
}

static void Print_Robot_Status(void)
{
    static const uint8_t channels[ROBOT_SERVO_COUNT] =
    {
        RR_HIP_CHANNEL,
        RR_UPPER_CHANNEL,
        RR_KNEE_CHANNEL,
        RL_HIP_CHANNEL,
        RL_UPPER_CHANNEL,
        RL_KNEE_CHANNEL,
        FR_HIP_CHANNEL,
        FR_UPPER_CHANNEL,
        FR_KNEE_CHANNEL,
        FL_HIP_CHANNEL,
        FL_UPPER_CHANNEL,
        FL_KNEE_CHANNEL
    };

    char message[64];
    uint16_t pulse_us;

    UART_Print("\r\nCurrent tracked servo positions:\r\n");

    for (uint8_t index = 0U; index < ROBOT_SERVO_COUNT; index++)
    {
        if (Robot_GetServoPulseTracked(channels[index], &pulse_us) == HAL_OK)
        {
            snprintf(
                message,
                sizeof(message),
                "CH%u = %u us\r\n",
                channels[index],
                pulse_us
            );
        }
        else
        {
            snprintf(
                message,
                sizeof(message),
                "CH%u = not initialized\r\n",
                channels[index]
            );
        }

        UART_Print(message);
    }

    UART_Print("\r\n");
}


static void String_ToLower(char *text)
{
    if (text == NULL)
    {
        return;
    }

    while (*text != '\0')
    {
        *text = (char)tolower((unsigned char)*text);
        text++;
    }
}


static HAL_StatusTypeDef Move_Servo_Tracked_Smooth(
    uint8_t channel,
    uint16_t target_us,
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    uint16_t current_us;

    if (step_us == 0U)
    {
        return HAL_ERROR;
    }

    if (Robot_GetServoPulseTracked(channel, &current_us) != HAL_OK)
    {
        return HAL_ERROR;
    }

    while (current_us != target_us)
    {
        if (current_us < target_us)
        {
            uint32_t next_value = (uint32_t)current_us + step_us;

            if (next_value > target_us)
            {
                next_value = target_us;
            }

            current_us = (uint16_t)next_value;
        }
        else
        {
            if (current_us > ((uint32_t)target_us + step_us))
            {
                current_us -= step_us;
            }
            else
            {
                current_us = target_us;
            }
        }

        if (Robot_SetServoPulseTracked(channel, current_us) != HAL_OK)
        {
            return HAL_ERROR;
        }

        HAL_Delay(step_delay_ms);
    }

    return HAL_OK;
}


static void Process_Serial_Command(void)
{
    uint8_t rx_character;
    char rx_line[64];
    char message[96];
    uint8_t index = 0U;
    unsigned int entered_channel = 0U;
    unsigned int entered_pulse = 0U;

    memset(rx_line, 0, sizeof(rx_line));
    UART_Print("> ");

    while (1)
    {
        HAL_StatusTypeDef receive_status;

        receive_status = HAL_UART_Receive(
            &huart3,
            &rx_character,
            1U,
            HAL_MAX_DELAY
        );

        if (receive_status != HAL_OK)
        {
            HAL_UART_AbortReceive(&huart3);
            __HAL_UART_CLEAR_OREFLAG(&huart3);
            __HAL_UART_CLEAR_FEFLAG(&huart3);
            __HAL_UART_CLEAR_NEFLAG(&huart3);
            __HAL_UART_CLEAR_PEFLAG(&huart3);

            memset(rx_line, 0, sizeof(rx_line));
            index = 0U;

            UART_Print(
                "\r\nUART receive error recovered. "
                "Please send the command again.\r\n> "
            );
            continue;
        }

        if ((rx_character == '\r') || (rx_character == '\n'))
        {
            if (index == 0U)
            {
                continue;
            }
            break;
        }

        if ((rx_character == 0x08U) || (rx_character == 0x7FU))
        {
            if (index > 0U)
            {
                index--;
                rx_line[index] = '\0';
            }
            continue;
        }

        if (index < (sizeof(rx_line) - 1U))
        {
            rx_line[index] = (char)rx_character;
            index++;
            rx_line[index] = '\0';
        }
        else
        {
            memset(rx_line, 0, sizeof(rx_line));
            index = 0U;
            UART_Print("\r\nCommand too long. Send it again.\r\n> ");
        }
    }

    UART_Print("\r\n");
    String_ToLower(rx_line);

    if (strcmp(rx_line, "stand") == 0)
    {
        UART_Print("Moving to standing pose...\r\n");
        if (Robot_SetStandingPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Standing pose command failed.\r\n\r\n");
            return;
        }
        UART_Print("Standing pose reached.\r\n\r\n");
        return;
    }

    if ((strcmp(rx_line, "ready") == 0) ||
        (strcmp(rx_line, "medium") == 0))
    {
        UART_Print("Moving to ready pose...\r\n");
        if (Robot_SetReadyPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Ready pose command failed.\r\n\r\n");
            return;
        }
        UART_Print("Ready pose reached.\r\n\r\n");
        return;
    }

    if ((strcmp(rx_line, "deep") == 0) ||
        (strcmp(rx_line, "crouch") == 0))
    {
        UART_Print("Moving to deep crouch pose...\r\n");
        if (Robot_SetDeepCrouchPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Deep crouch command failed.\r\n\r\n");
            return;
        }
        UART_Print("Deep crouch pose reached.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "center") == 0)
    {
        UART_Print("Returning to centered ready pose...\r\n");
        if (Robot_GaitCenter() != HAL_OK)
        {
            UART_Print("ERROR: Center pose command failed.\r\n\r\n");
            return;
        }
        UART_Print("Centered ready pose reached.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "left") == 0)
    {
        UART_Print("Shifting body weight left...\r\n");
        if (Robot_SetShiftLeftPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Left-shift command failed.\r\n\r\n");
            return;
        }
        UART_Print("Left weight shift reached.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "right") == 0)
    {
        UART_Print("Shifting body weight right...\r\n");
        if (Robot_SetShiftRightPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Right-shift command failed.\r\n\r\n");
            return;
        }
        UART_Print("Right weight shift reached.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "forward") == 0)
    {
        UART_Print("Shifting body weight forward...\r\n");
        if (Robot_SetShiftForwardPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Forward-shift command failed.\r\n\r\n");
            return;
        }
        UART_Print("Forward weight shift reached.\r\n\r\n");
        return;
    }

    if ((strcmp(rx_line, "back") == 0) ||
        (strcmp(rx_line, "backward") == 0))
    {
        UART_Print("Shifting body weight backward...\r\n");
        if (Robot_SetShiftBackPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Back-shift command failed.\r\n\r\n");
            return;
        }
        UART_Print("Backward weight shift reached.\r\n\r\n");
        return;
    }

  if (strcmp(rx_line, "lift_fr") == 0)
{
    UART_Print("Lifting front-right foot...\r\n");
    if (Robot_SetFrontRightLiftPoseSmooth(
            ROBOT_DEFAULT_STEP_US,
            ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
    {
        UART_Print("ERROR: Front-right foot lift failed.\r\n\r\n");
        return;
    }
UART_Print("Front-right foot lift completed.\r\n\r\n");
return;
}

if (strcmp(rx_line, "generic_lift_fr") == 0)
{
    UART_Print(
        "Testing front-right lift through generic leg engine...\r\n"
    );

    if (Robot_SetLegPoseSmooth(
            ROBOT_LEG_FRONT_RIGHT,
            FR_HIP_LIFT_FR_US,
            FR_UPPER_LIFT_FR_US,
            FR_KNEE_LIFT_FR_US,
            ROBOT_DEFAULT_STEP_US,
            ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
    {
        UART_Print(
            "ERROR: Generic front-right lift failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Generic front-right lift completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "generic_swing_fr") == 0)
{
    UART_Print(
        "Testing front-right forward swing through generic leg engine...\r\n"
    );

    if (Robot_SetLegPoseSmooth(
            ROBOT_LEG_FRONT_RIGHT,
            FR_HIP_SWING_FR_FORWARD_US,
            FR_UPPER_SWING_FR_FORWARD_US,
            FR_KNEE_SWING_FR_FORWARD_US,
            ROBOT_DEFAULT_STEP_US,
            ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
    {
        UART_Print(
            "ERROR: Generic front-right forward swing failed.\r\n\r\n"
        );
        return;
    }


    UART_Print(
        "Generic front-right forward swing completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "generic_place_fr") == 0)
{
    UART_Print(
        "Testing front-right forward placement through generic leg engine...\r\n"
    );

    if (Robot_SetLegPoseSmooth(
            ROBOT_LEG_FRONT_RIGHT,
            FR_HIP_PLACE_FR_FORWARD_US,
            FR_UPPER_PLACE_FR_FORWARD_US,
            FR_KNEE_PLACE_FR_FORWARD_US,
            ROBOT_DEFAULT_STEP_US,
            ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
    {
        UART_Print(
            "ERROR: Generic front-right forward placement failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Generic front-right forward placement completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "generic_lift_fl") == 0)
{
    UART_Print(
        "Testing mirrored front-left lift...\r\n"
    );

    if (Robot_SetLegPoseSmooth(
            ROBOT_LEG_FRONT_LEFT,
            FL_HIP_LIFT_TEST_US,
            FL_UPPER_LIFT_TEST_US,
            FL_KNEE_LIFT_TEST_US,
            ROBOT_DEFAULT_STEP_US,
            ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
    {
        UART_Print(
            "ERROR: Mirrored front-left lift failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Mirrored front-left lift completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "generic_swing_fl") == 0)
{
    UART_Print(
        "Testing mirrored front-left forward swing...\r\n"
    );

    if (Robot_SetLegPoseSmooth(
            ROBOT_LEG_FRONT_LEFT,
            FL_HIP_SWING_FORWARD_TEST_US,
            FL_UPPER_SWING_FORWARD_TEST_US,
            FL_KNEE_SWING_FORWARD_TEST_US,
            ROBOT_DEFAULT_STEP_US,
            ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
    {
        UART_Print(
            "ERROR: Mirrored front-left forward swing failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Mirrored front-left forward swing completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "generic_place_fl") == 0)
{
    UART_Print(
        "Testing mirrored front-left forward placement...\r\n"
    );

    if (Robot_SetLegPoseSmooth(
            ROBOT_LEG_FRONT_LEFT,
            FL_HIP_PLACE_FORWARD_TEST_US,
            FL_UPPER_PLACE_FORWARD_TEST_US,
            FL_KNEE_PLACE_FORWARD_TEST_US,
            ROBOT_DEFAULT_STEP_US,
            ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
    {
        UART_Print(
            "ERROR: Mirrored front-left forward placement failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Mirrored front-left forward placement completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "test_lift_fl") == 0)
{
    UART_Print(
        "Shifting weight right and testing front-left lift...\r\n"
    );

    if (Robot_GaitTestFrontLeftLift() != HAL_OK)
    {
        UART_Print(
            "ERROR: Front-left support/lift test failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Front-left support/lift test completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "test_swing_fl") == 0)
{
    UART_Print(
        "Shifting weight right, lifting, and swinging front-left leg...\r\n"
    );

    if (Robot_GaitTestFrontLeftSwing() != HAL_OK)
    {
        UART_Print(
            "ERROR: Front-left support/lift/swing test failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Front-left support/lift/swing test completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "test_step_fl") == 0)
{
    UART_Print(
        "Executing provisional complete front-left step...\r\n"
    );

    if (Robot_GaitTestFrontLeftStep() != HAL_OK)
    {
        UART_Print(
            "ERROR: Front-left complete step test failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Front-left complete step test completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "test_lift_rr") == 0)
{
    UART_Print(
        "Shifting weight left and testing rear-right lift...\r\n"
    );

    if (Robot_GaitTestRearRightLift() != HAL_OK)
    {
        UART_Print(
            "ERROR: Rear-right support/lift test failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Rear-right support/lift test completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "test_swing_rr") == 0)
{
    UART_Print(
        "Establishing support, lifting, and swinging rear-right leg...\r\n"
    );

    if (Robot_GaitTestRearRightSwing() != HAL_OK)
    {
        UART_Print(
            "ERROR: Rear-right support/lift/swing test failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Rear-right support/lift/swing test completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "test_step_rr") == 0)
{
    UART_Print(
        "Executing complete verified rear-right step...\r\n"
    );

    if (Robot_GaitTestRearRightStep() != HAL_OK)
    {
        UART_Print(
            "ERROR: Rear-right complete step failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Rear-right complete step completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "test_lift_rl") == 0)
{
    UART_Print(
        "Establishing support and lifting rear-left leg...\r\n"
    );

    if (Robot_GaitTestRearLeftLift() != HAL_OK)
    {
        UART_Print(
            "ERROR: Rear-left support/lift test failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Rear-left support/lift test completed.\r\n\r\n"
    );
    return;
}

if (strcmp(rx_line, "test_step_rl") == 0)
{
    UART_Print(
        "Executing complete verified rear-left step...\r\n"
    );

    if (Robot_GaitTestRearLeftStep() != HAL_OK)
    {
        UART_Print(
            "ERROR: Rear-left complete step failed.\r\n\r\n"
        );
        return;
    }

    UART_Print(
        "Rear-left complete step completed.\r\n\r\n"
    );
    return;
}

    if (strcmp(rx_line, "swing_fr_low") == 0)
    {
        UART_Print("Moving lifted front-right foot to low swing...\r\n");
        if (Robot_SetFrontRightSwingLowPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Front-right low swing failed.\r\n\r\n");
            return;
        }
        UART_Print("Front-right low swing position reached.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "swing_fr_high") == 0)
    {
        UART_Print("Moving lifted front-right foot to high swing...\r\n");
        if (Robot_SetFrontRightSwingHighPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Front-right high swing failed.\r\n\r\n");
            return;
        }
        UART_Print("Front-right high swing position reached.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "swing_fr_forward") == 0)
    {
        UART_Print("Swinging front-right foot forward...\r\n");
        if (Robot_SetFrontRightSwingForwardPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Front-right forward swing failed.\r\n\r\n");
            return;
        }
        UART_Print("Front-right forward swing reached.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "place_fr") == 0)
    {
        UART_Print("Placing front-right foot down...\r\n");
        if (Robot_SetFrontRightPlacePoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Front-right foot placement failed.\r\n\r\n");
            return;
        }
        UART_Print("Front-right foot placed.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "place_fr_forward") == 0)
    {
        UART_Print("Placing front-right foot forward...\r\n");
        if (Robot_SetFrontRightPlaceForwardPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Front-right forward placement failed.\r\n\r\n");
            return;
        }
        UART_Print("Front-right foot placed forward.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "step_fr") == 0)
    {
        UART_Print("Executing calibrated front-right forward step...\r\n");
        if (Robot_GaitStepFrontRight() != HAL_OK)
        {
            UART_Print("ERROR: Front-right gait step failed.\r\n\r\n");
            return;
        }
        UART_Print("Front-right forward step completed.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "step_fr_low") == 0)
    {
        UART_Print("Testing front-right planted step at low CH9...\r\n");

        if (Robot_SetReadyPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK ||
            Robot_SetFrontRightLiftPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK ||
            Robot_SetFrontRightSwingLowPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK ||
            Move_Servo_Tracked_Smooth(
                FR_KNEE_CHANNEL,
                FR_KNEE_PREP_FR_US,
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: Low-value planted step failed.\r\n\r\n");
            return;
        }

        UART_Print("Low-value planted step reached.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "step_fr_high") == 0)
    {
        UART_Print("Testing front-right planted step at high CH9...\r\n");

        if (Robot_SetReadyPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK ||
            Robot_SetFrontRightLiftPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK ||
            Robot_SetFrontRightSwingHighPoseSmooth(
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK ||
            Move_Servo_Tracked_Smooth(
                FR_KNEE_CHANNEL,
                FR_KNEE_PREP_FR_US,
                ROBOT_DEFAULT_STEP_US,
                ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
        {
            UART_Print("ERROR: High-value planted step failed.\r\n\r\n");
            return;
        }

        UART_Print("High-value planted step reached.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "recover_fr") == 0)
    {
        UART_Print("Recovering front-right foot...\r\n");
        if (Robot_GaitRecoverFrontRight() != HAL_OK)
        {
            UART_Print("ERROR: Front-right recovery failed.\r\n\r\n");
            return;
        }
        UART_Print("Front-right foot recovered.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "imu_status") == 0)
    {
        Print_BNO085_Status();
        return;
    }

    if (strcmp(rx_line, "imu_reset") == 0)
    {
        UART_Print("Resetting BNO085...\r\n");
        BNO085_HardwareReset(&hbno085);

        if (BNO085_CheckPresence(&hbno085) == HAL_OK)
        {
            UART_Print("BNO085 detected.\r\n");
        }
        else
        {
            UART_Print("ERROR: BNO085 not detected.\r\n");
        }

        Print_BNO085_Status();
        return;
    }

    if (strcmp(rx_line, "servos_off") == 0)
    {
        PCA9685_OutputsDisable();
        UART_Print("Servo outputs disabled.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "servos_on") == 0)
    {
        PCA9685_OutputsEnable();
        UART_Print("Servo outputs enabled.\r\n\r\n");
        return;
    }

    if (strcmp(rx_line, "status") == 0)
    {
        Print_Robot_Status();
        return;
    }

    if (strcmp(rx_line, "map") == 0)
    {
        Print_Servo_Map();
        return;
    }

    if (strcmp(rx_line, "help") == 0)
    {
        Print_Help();
        return;
    }

    if (sscanf(rx_line, "%u %u", &entered_channel, &entered_pulse) != 2)
    {
        UART_Print("Invalid command. Type help for valid commands.\r\n\r\n");
        return;
    }

    if (entered_channel > 15U)
    {
        UART_Print("Invalid channel. Allowed channels are 0 through 15.\r\n\r\n");
        return;
    }

    if ((entered_pulse < ROBOT_SERVO_MIN_US) ||
        (entered_pulse > ROBOT_SERVO_MAX_US))
    {
        snprintf(
            message,
            sizeof(message),
            "Invalid pulse. Allowed range is %u through %u us.\r\n\r\n",
            ROBOT_SERVO_MIN_US,
            ROBOT_SERVO_MAX_US
        );
        UART_Print(message);
        return;
    }

    if (Robot_SetServoPulseTracked(
            (uint8_t)entered_channel,
            (uint16_t)entered_pulse) != HAL_OK)
    {
        UART_Print("ERROR: PCA9685 servo command failed.\r\n\r\n");
        return;
    }

    snprintf(
        message,
        sizeof(message),
        "SUCCESS: Channel %u commanded to %u us.\r\n\r\n",
        entered_channel,
        entered_pulse
    );
    UART_Print(message);
}

/* USER CODE END 0 */
/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ETH_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_I2C1_Init();
/* USER CODE BEGIN 2 */

HAL_Delay(500U);

UART_Print("\r\n");
UART_Print("========================================\r\n");
UART_Print("STM32 Robot Dog Controller\r\n");
UART_Print("Safe hardware startup beginning\r\n");
UART_Print("========================================\r\n");

/*
 * Step 1:
 * Keep all servo PWM outputs disabled.
 */
PCA9685_OutputsDisable();
UART_Print("PCA9685 outputs disabled through OE.\r\n");

/*
 * Step 2:
 * Initialize and hardware-reset the BNO085.
 */
UART_Print("Resetting and detecting BNO085...\r\n");

if (BNO085_Init(
        &hbno085,
        &hi2c1,
        BNO085_RST_GPIO_PORT,
        BNO085_RST_GPIO_PIN,
        BNO085_INT_GPIO_PORT,
        BNO085_INT_GPIO_PIN) == HAL_OK)
{
    char message[64];

    snprintf(
        message,
        sizeof(message),
        "BNO085 detected at I2C address 0x%02X.\r\n",
        BNO085_GetAddress(&hbno085)
    );

    UART_Print(message);
}
else
{
    UART_Print(
        "WARNING: BNO085 was not detected at 0x4A or 0x4B.\r\n"
    );
}

/*
 * Step 3:
 * Scan the complete I2C bus.
 */
I2C_Scan();

/*
 * Step 4:
 * Initialize the PCA9685 while its outputs remain disabled.
 */
UART_Print("Initializing PCA9685...\r\n");

if (PCA9685_Init(&hi2c1) != HAL_OK)
{
    UART_Print("ERROR: PCA9685 initialization failed.\r\n");
    Error_Handler();
}

UART_Print("PCA9685 initialization successful.\r\n");

if (PCA9685_SetPWMFrequency(
        ROBOT_SERVO_FREQUENCY_HZ) != HAL_OK)
{
    UART_Print("ERROR: PCA9685 frequency setup failed.\r\n");
    Error_Handler();
}

UART_Print("PCA9685 frequency set to 50 Hz.\r\n");

/*
 * Step 5:
 * Load the standing pose while OE still disables the physical
 * PWM outputs. The PCA9685 registers are updated, but the servos
 * remain disabled.
 */
UART_Print("Loading standing pose with servo outputs disabled...\r\n");

if (Robot_SetStandingPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS) != HAL_OK)
{
    UART_Print("ERROR: Could not load standing pose.\r\n");
    Error_Handler();
}

UART_Print("Standing pose loaded into PCA9685 registers.\r\n");

/*
 * Give the system time to stabilize before enabling servo PWM.
 */
HAL_Delay(500U);

UART_Print("Keep hands clear of all robot legs.\r\n");
UART_Print("Enabling PCA9685 servo outputs...\r\n");

/*
 * Step 6:
 * Enable the servo outputs only after all initialization succeeds.
 */
PCA9685_OutputsEnable();

UART_Print("Servo outputs enabled.\r\n");
UART_Print("Standing pose active.\r\n");

Print_BNO085_Status();

UART_Print("Robot command interface ready.\r\n");
UART_Print("Type help to display available commands.\r\n\r\n");

Print_Help();

/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

	  /* USER CODE BEGIN 3 */

	  Process_Serial_Command();

	  /* USER CODE END 3 */
}
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ETH Initialization Function
  * @param None
  * @retval None
  */
static void MX_ETH_Init(void)
{

  /* USER CODE BEGIN ETH_Init 0 */

  /* USER CODE END ETH_Init 0 */

   static uint8_t MACAddr[6];

  /* USER CODE BEGIN ETH_Init 1 */

  /* USER CODE END ETH_Init 1 */
  heth.Instance = ETH;
  MACAddr[0] = 0x00;
  MACAddr[1] = 0x80;
  MACAddr[2] = 0xE1;
  MACAddr[3] = 0x00;
  MACAddr[4] = 0x00;
  MACAddr[5] = 0x00;
  heth.Init.MACAddr = &MACAddr[0];
  heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  heth.Init.TxDesc = DMATxDscrTab;
  heth.Init.RxDesc = DMARxDscrTab;
  heth.Init.RxBuffLen = 1524;

  /* USER CODE BEGIN MACADDRESS */

  /* USER CODE END MACADDRESS */

  if (HAL_ETH_Init(&heth) != HAL_OK)
  {
    Error_Handler();
  }

  memset(&TxConfig, 0 , sizeof(ETH_TxPacketConfig));
  TxConfig.Attributes = ETH_TX_PACKETS_FEATURES_CSUM | ETH_TX_PACKETS_FEATURES_CRCPAD;
  TxConfig.ChecksumCtrl = ETH_CHECKSUM_IPHDR_PAYLOAD_INSERT_PHDR_CALC;
  TxConfig.CRCPadCtrl = ETH_CRC_PAD_INSERT;
  /* USER CODE BEGIN ETH_Init 2 */

  /* USER CODE END ETH_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x2010091A;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /* Configure safe output levels before configuring output modes. */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, PCA9685_OE_GPIO_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, BNO085_RST_GPIO_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(
      USB_PowerSwitchOn_GPIO_Port,
      USB_PowerSwitchOn_Pin,
      GPIO_PIN_RESET
  );

  /* Configure USER button. */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /* Configure onboard LEDs. */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* Configure PB10 as input. */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* Configure USB power switch output. */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /* Configure USB over-current input. */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* PCA9685 OE on PB3: active-low output enable. */
  GPIO_InitStruct.Pin = PCA9685_OE_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PCA9685_OE_GPIO_PORT, &GPIO_InitStruct);
  PCA9685_OutputsDisable();

  /* BNO085 INT on PB4: active-low polled input. */
  GPIO_InitStruct.Pin = BNO085_INT_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BNO085_INT_GPIO_PORT, &GPIO_InitStruct);

  /* BNO085 RST on PB5: active-low output. */
  GPIO_InitStruct.Pin = BNO085_RST_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BNO085_RST_GPIO_PORT, &GPIO_InitStruct);

  HAL_GPIO_WritePin(
      BNO085_RST_GPIO_PORT,
      BNO085_RST_GPIO_PIN,
      GPIO_PIN_RESET
  );

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */