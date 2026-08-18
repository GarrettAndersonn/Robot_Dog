#ifndef INC_ROBOT_POSE_H_
#define INC_ROBOT_POSE_H_

#include "stm32f7xx_hal.h"
#include <stdint.h>

/* ================================================================
 * Logical robot leg identifiers
 * ================================================================ */

typedef enum
{
    ROBOT_LEG_REAR_RIGHT = 0,
    ROBOT_LEG_REAR_LEFT,
    ROBOT_LEG_FRONT_RIGHT,
    ROBOT_LEG_FRONT_LEFT
} RobotLeg_t;

/* ================================================================
 * Basic robot poses
 * ================================================================ */

HAL_StatusTypeDef Robot_SetStandingPose(void);

HAL_StatusTypeDef Robot_SetStandingPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

HAL_StatusTypeDef Robot_SetReadyPose(void);

HAL_StatusTypeDef Robot_SetReadyPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

HAL_StatusTypeDef Robot_SetDeepCrouchPose(void);

HAL_StatusTypeDef Robot_SetDeepCrouchPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

/* ================================================================
 * Weight-shift poses
 * ================================================================ */

HAL_StatusTypeDef Robot_SetShiftLeftPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

HAL_StatusTypeDef Robot_SetShiftRightPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

HAL_StatusTypeDef Robot_SetShiftForwardPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

HAL_StatusTypeDef Robot_SetShiftBackPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

/*
 * Center is the calibrated ready pose.
 */
HAL_StatusTypeDef Robot_SetCenterPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

/* ================================================================
 * Generic single-leg motion
 * ================================================================ */

/*
 * Smoothly moves one selected leg while preserving the currently
 * tracked positions of all other installed servos.
 */
HAL_StatusTypeDef Robot_SetLegPoseSmooth(
    RobotLeg_t leg,
    uint16_t hip_us,
    uint16_t upper_us,
    uint16_t knee_us,
    uint16_t step_us,
    uint32_t step_delay_ms
);

/* ================================================================
 * Single-leg testing
 * ================================================================ */

/*
 * Moves into the front-right leg lift pose.
 *
 * The robot should already be in the left-shift/preparation pose
 * before this function is called.
 */
 HAL_StatusTypeDef Robot_SetFrontRightPrepPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);
HAL_StatusTypeDef Robot_SetFrontRightLiftPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

/*
 * Places the front-right foot back down by returning to the
 * left-shift pose.
 */
HAL_StatusTypeDef Robot_SetFrontRightPlacePoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);/*
 * Moves the lifted front-right leg toward the low CH9 test value.
 */
HAL_StatusTypeDef Robot_SetFrontRightSwingLowPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

/*
 * Moves the lifted front-right leg toward the high CH9 test value.
 */
HAL_StatusTypeDef Robot_SetFrontRightSwingHighPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);



/* ================================================================
 * Tracked manual-servo control
 * ================================================================ */

HAL_StatusTypeDef Robot_SetServoPulseTracked(
    uint8_t channel,
    uint16_t pulse_us
);

HAL_StatusTypeDef Robot_GetServoPulseTracked(
    uint8_t channel,
    uint16_t *pulse_us
);

uint8_t Robot_IsServoChannel(uint8_t channel);

HAL_StatusTypeDef Robot_SetFrontRightSwingForwardPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

HAL_StatusTypeDef Robot_SetFrontRightPlaceForwardPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
);

#endif /* INC_ROBOT_POSE_H_ */