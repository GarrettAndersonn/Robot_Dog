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
HAL_StatusTypeDef Robot_GaitTestFrontLeftLift(void)
{
    HAL_StatusTypeDef status;

    /*
     * Phase 1:
     * Move the body toward the robot's right side.
     *
     * This is intended to unload the front-left foot before
     * removing it from the ground.
     */
    status = Robot_SetShiftRightPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Give the chassis time to physically settle before lifting.
     */
    HAL_Delay(400U);

    /*
     * Phase 2:
     * Lift only the front-left leg.
     *
     * Robot_SetLegPoseSmooth() begins from the currently tracked
     * robot pose, so the other three legs remain in the right-shift
     * support position.
     *
     * FL lift values are still experimental.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_LIFT_TEST_US,
        FL_UPPER_LIFT_TEST_US,
        FL_KNEE_LIFT_TEST_US,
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

HAL_StatusTypeDef Robot_GaitTestFrontLeftSwing(void)
{
    HAL_StatusTypeDef status;

    /*
     * Phase 1:
     * Shift body weight to the right to unload the front-left leg.
     */
    status = Robot_SetShiftRightPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(400U);

    /*
     * Phase 2:
     * Lift the front-left leg using the physically successful
     * provisional lift values.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_LIFT_TEST_US,
        FL_UPPER_LIFT_TEST_US,
        FL_KNEE_LIFT_TEST_US,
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
     * Swing the lifted front-left leg forward.
     *
     * These forward-swing values are still experimental.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_SWING_FORWARD_TEST_US,
        FL_UPPER_SWING_FORWARD_TEST_US,
        FL_KNEE_SWING_FORWARD_TEST_US,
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

HAL_StatusTypeDef Robot_GaitTestFrontLeftStep(void)
{
    HAL_StatusTypeDef status;

    /*
     * Phase 1:
     * Shift body weight to the right.
     */
    status = Robot_SetShiftRightPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(400U);

    /*
     * Phase 2:
     * Lift the front-left leg.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_LIFT_TEST_US,
        FL_UPPER_LIFT_TEST_US,
        FL_KNEE_LIFT_TEST_US,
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
     * Swing the lifted front-left leg forward.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_SWING_FORWARD_TEST_US,
        FL_UPPER_SWING_FORWARD_TEST_US,
        FL_KNEE_SWING_FORWARD_TEST_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    /*
     * Phase 4:
     * Lower the front-left foot at the provisional
     * forward-placement position.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_PLACE_FORWARD_TEST_US,
        FL_UPPER_PLACE_FORWARD_TEST_US,
        FL_KNEE_PLACE_FORWARD_TEST_US,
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
HAL_StatusTypeDef Robot_GaitTestRearRightLift(void)
{
    HAL_StatusTypeDef status;

    /*
     * Phase 1:
     * Begin with the existing left weight shift.
     *
     * This moves the body away from the rear-right side before
     * making any additional support-leg corrections.
     */
    status = Robot_SetShiftLeftPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(300U);

    /*
     * Phase 2:
     * Extend the front-right support leg slightly farther.
     *
     * Robot_SetLegPoseSmooth() preserves every other currently
     * tracked servo position.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_RIGHT,
        FR_HIP_PREP_RR_TEST_US,
        FR_UPPER_PREP_RR_TEST_US,
        FR_KNEE_PREP_RR_TEST_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(200U);

    /*
     * Phase 3:
     * Move the front-left support leg slightly outward and
     * forward.
     *
     * Physical FL direction mapping:
     *   lower CH12 = outward
     *   lower CH13 = forward
     */
   /* Rear-left support */
status = Robot_SetLegPoseSmooth(
    ROBOT_LEG_REAR_LEFT,
    RL_HIP_SUPPORT_RR_US,
    RL_UPPER_SUPPORT_RR_US,
    RL_KNEE_SUPPORT_RR_US,
    ROBOT_DEFAULT_STEP_US,
    ROBOT_DEFAULT_STEP_DELAY_MS
);

if (status != HAL_OK)
{
    return status;
}

/* Front-right support */
status = Robot_SetLegPoseSmooth(
    ROBOT_LEG_FRONT_RIGHT,
    FR_HIP_SUPPORT_RR_US,
    FR_UPPER_SUPPORT_RR_US,
    FR_KNEE_SUPPORT_RR_US,
    ROBOT_DEFAULT_STEP_US,
    ROBOT_DEFAULT_STEP_DELAY_MS
);

if (status != HAL_OK)
{
    return status;
}

/* Front-left support */
status = Robot_SetLegPoseSmooth(
    ROBOT_LEG_FRONT_LEFT,
    FL_HIP_SUPPORT_RR_US,
    FL_UPPER_SUPPORT_RR_US,
    FL_KNEE_SUPPORT_RR_US,
    ROBOT_DEFAULT_STEP_US,
    ROBOT_DEFAULT_STEP_DELAY_MS
);

if (status != HAL_OK)
{
    return status;
}

HAL_Delay(500U);

/* Rear-right lift */
status = Robot_SetLegPoseSmooth(
    ROBOT_LEG_REAR_RIGHT,
    RR_HIP_LIFT_RR_US,
    RR_UPPER_LIFT_RR_US,
    RR_KNEE_LIFT_RR_US,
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

HAL_StatusTypeDef Robot_GaitTestRearRightSwing(void)
{
    HAL_StatusTypeDef status;

    /*
     * Phase 1:
     * Start from the known ready pose.
     */
    status = Robot_SetReadyPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(250U);

    /*
     * Phase 2:
     * Move rear-left into the verified RR support pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_LEFT,
        RL_HIP_SUPPORT_RR_US,
        RL_UPPER_SUPPORT_RR_US,
        RL_KNEE_SUPPORT_RR_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Phase 3:
     * Move front-right into the verified RR support pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_RIGHT,
        FR_HIP_SUPPORT_RR_US,
        FR_UPPER_SUPPORT_RR_US,
        FR_KNEE_SUPPORT_RR_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Phase 4:
     * Move front-left into the verified RR support pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_SUPPORT_RR_US,
        FL_UPPER_SUPPORT_RR_US,
        FL_KNEE_SUPPORT_RR_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Let the robot settle onto the three support legs.
     */
    HAL_Delay(500U);

    /*
     * Phase 5:
     * Lift the rear-right leg.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_RIGHT,
        RR_HIP_LIFT_RR_US,
        RR_UPPER_LIFT_RR_US,
        RR_KNEE_LIFT_RR_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    /*
     * Phase 6:
     * Swing the lifted rear-right leg forward.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_RIGHT,
        RR_HIP_SWING_RR_FORWARD_US,
        RR_UPPER_SWING_RR_FORWARD_US,
        RR_KNEE_SWING_RR_FORWARD_US,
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

HAL_StatusTypeDef Robot_GaitTestRearRightStep(void)
{
    HAL_StatusTypeDef status;

    /*
     * Phase 1:
     * Begin from the known ready pose.
     */
    status = Robot_SetReadyPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(250U);

    /*
     * Phase 2:
     * Rear-left moves to the verified RR support pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_LEFT,
        RL_HIP_SUPPORT_RR_US,
        RL_UPPER_SUPPORT_RR_US,
        RL_KNEE_SUPPORT_RR_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Phase 3:
     * Front-right moves to the verified RR support pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_RIGHT,
        FR_HIP_SUPPORT_RR_US,
        FR_UPPER_SUPPORT_RR_US,
        FR_KNEE_SUPPORT_RR_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Phase 4:
     * Front-left moves to the verified RR support pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_SUPPORT_RR_US,
        FL_UPPER_SUPPORT_RR_US,
        FL_KNEE_SUPPORT_RR_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Allow the robot to settle on the three support legs.
     */
    HAL_Delay(500U);

    /*
     * Phase 5:
     * Lift rear-right using the verified lift pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_RIGHT,
        RR_HIP_LIFT_RR_US,
        RR_UPPER_LIFT_RR_US,
        RR_KNEE_LIFT_RR_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    /*
     * Phase 6:
     * Swing rear-right forward.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_RIGHT,
        RR_HIP_SWING_RR_FORWARD_US,
        RR_UPPER_SWING_RR_FORWARD_US,
        RR_KNEE_SWING_RR_FORWARD_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    /*
     * Phase 7:
     * Place rear-right at the physically verified
     * forward planted position.
     *
     * Verified:
     * CH0 = 1800 us
     * CH1 = 2100 us
     * CH2 = 1700 us
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_RIGHT,
        RR_HIP_PLACE_RR_FORWARD_US,
        RR_UPPER_PLACE_RR_FORWARD_US,
        RR_KNEE_PLACE_RR_FORWARD_US,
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

HAL_StatusTypeDef Robot_GaitTestRearLeftLift(void)
{
    HAL_StatusTypeDef status;

    /*
     * Phase 1:
     * Begin from the known ready pose.
     */
    status = Robot_SetReadyPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(250U);

    /*
     * Phase 2:
     * Move rear-right into the physically verified
     * rear-left support position.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_RIGHT,
        RR_HIP_SUPPORT_RL_US,
        RR_UPPER_SUPPORT_RL_US,
        RR_KNEE_SUPPORT_RL_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Phase 3:
     * Move front-right into the physically verified
     * rear-left support position.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_RIGHT,
        FR_HIP_SUPPORT_RL_US,
        FR_UPPER_SUPPORT_RL_US,
        FR_KNEE_SUPPORT_RL_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Phase 4:
     * Move front-left into the physically verified
     * rear-left support position.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_SUPPORT_RL_US,
        FL_UPPER_SUPPORT_RL_US,
        FL_KNEE_SUPPORT_RL_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Give the chassis time to settle onto RR + FR + FL.
     */
    HAL_Delay(500U);

    /*
     * Phase 5:
     * Lift rear-left using the physically verified values.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_LEFT,
        RL_HIP_LIFT_RL_US,
        RL_UPPER_LIFT_RL_US,
        RL_KNEE_LIFT_RL_US,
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

HAL_StatusTypeDef Robot_GaitTestRearLeftStep(void)
{
    HAL_StatusTypeDef status;

    /*
     * Phase 1:
     * Start from the known ready pose.
     */
    status = Robot_SetReadyPoseSmooth(
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(250U);

    /*
     * Phase 2:
     * Move rear-right into the verified RL support pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_RIGHT,
        RR_HIP_SUPPORT_RL_US,
        RR_UPPER_SUPPORT_RL_US,
        RR_KNEE_SUPPORT_RL_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Phase 3:
     * Move front-right into the verified RL support pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_RIGHT,
        FR_HIP_SUPPORT_RL_US,
        FR_UPPER_SUPPORT_RL_US,
        FR_KNEE_SUPPORT_RL_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Phase 4:
     * Move front-left into the verified RL support pose.
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_FRONT_LEFT,
        FL_HIP_SUPPORT_RL_US,
        FL_UPPER_SUPPORT_RL_US,
        FL_KNEE_SUPPORT_RL_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * Allow the chassis to settle on RR + FR + FL.
     */
    HAL_Delay(500U);

    /*
     * Phase 5:
     * Lift the rear-left leg using the verified lift pose.
     *
     * Verified:
     * CH4 = 1370 us
     * CH5 = 750 us
     * CH6 = 2300 us
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_LEFT,
        RL_HIP_LIFT_RL_US,
        RL_UPPER_LIFT_RL_US,
        RL_KNEE_LIFT_RL_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    /*
     * Phase 6:
     * Swing the raised rear-left foot forward.
     *
     * Verified forward swing:
     * CH4 = 1370 us
     * CH5 = 800 us
     * CH6 = 2300 us
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_LEFT,
        RL_HIP_SWING_RL_FORWARD_US,
        RL_UPPER_SWING_RL_FORWARD_US,
        RL_KNEE_SWING_RL_FORWARD_US,
        ROBOT_DEFAULT_STEP_US,
        ROBOT_DEFAULT_STEP_DELAY_MS
    );

    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(ROBOT_GAIT_PHASE_DELAY_MS);

    /*
     * Phase 7:
     * Lower the rear-left foot into the verified
     * forward planted position.
     *
     * Verified placement:
     * CH4 = 1370 us
     * CH5 = 800 us
     * CH6 = 1700 us
     */
    status = Robot_SetLegPoseSmooth(
        ROBOT_LEG_REAR_LEFT,
        RL_HIP_PLACE_RL_FORWARD_US,
        RL_UPPER_PLACE_RL_FORWARD_US,
        RL_KNEE_PLACE_RL_FORWARD_US,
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
