#include "robot_gait.h"

#include "robot_config.h"
#include "robot_pose.h"

/*
 * Delay between major gait phases.
 *
 * This is separate from the smaller interpolation delay used by
 * Robot_MoveToPoseSmooth().
 */
#define ROBOT_GAIT_PHASE_DELAY_MS      150U


HAL_StatusTypeDef Robot_GaitStepFrontRight(void)
{
    HAL_StatusTypeDef status;

    /*
     * Phase 1:
     * Lift the front-right leg using the generic single-leg
     * motion engine.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_RIGHT,
        FR_HIP_LIFT_FR_US,
        FR_UPPER_LIFT_FR_US,
        FR_KNEE_LIFT_FR_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    /*
     * Phase 2:
     * Swing the raised front-right foot forward.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_RIGHT,
        FR_HIP_SWING_FR_FORWARD_US,
        FR_UPPER_SWING_FR_FORWARD_US,
        FR_KNEE_SWING_FR_FORWARD_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    /*
     * Phase 3:
     * Place the front-right foot at its physically verified
     * forward location.
     *
     * Current verified final values:
     *
     * CH8  = 1200 us
     * CH9  = 1850 us
     * CH10 = 2000 us
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_RIGHT,
        FR_HIP_PLACE_FR_FORWARD_US,
        FR_UPPER_PLACE_FR_FORWARD_US,
        FR_KNEE_PLACE_FR_FORWARD_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    return HAL_OK;
}

HAL_StatusTypeDef Robot_GaitRecoverFrontRight(void)
{
    HAL_StatusTypeDef status;

    /*
     * Lift the foot before pulling it back. This prevents dragging.
     */
    status = Robot_SetFrontRightLiftPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    /*
     * Return the front-right foot to the existing normal placement
     * pose.
     */
    status = Robot_SetFrontRightPlacePoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    return HAL_OK;
}


HAL_StatusTypeDef Robot_GaitCenter(void)
{
    return Robot_SetCenterPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );
}