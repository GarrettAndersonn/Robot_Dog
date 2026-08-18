#include "robot_pose.h"
#include "robot_config.h"
#include "pca9685.h"

/* ================================================================
 * Installed robot channels
 * ================================================================ */

static const uint8_t robot_channels[ROBOT_SERVO_COUNT] =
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

/* ================================================================
 * Stored robot poses
 * ================================================================ */

static const uint16_t standing_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_STAND_US,
    RR_UPPER_STAND_US,
    RR_KNEE_STAND_US,

    RL_HIP_STAND_US,
    RL_UPPER_STAND_US,
    RL_KNEE_STAND_US,

    FR_HIP_STAND_US,
    FR_UPPER_STAND_US,
    FR_KNEE_STAND_US,

    FL_HIP_STAND_US,
    FL_UPPER_STAND_US,
    FL_KNEE_STAND_US
};

static const uint16_t ready_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_READY_US,
    RR_UPPER_READY_US,
    RR_KNEE_READY_US,

    RL_HIP_READY_US,
    RL_UPPER_READY_US,
    RL_KNEE_READY_US,

    FR_HIP_READY_US,
    FR_UPPER_READY_US,
    FR_KNEE_READY_US,

    FL_HIP_READY_US,
    FL_UPPER_READY_US,
    FL_KNEE_READY_US
};

static const uint16_t deep_crouch_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_DEEP_CROUCH_US,
    RR_UPPER_DEEP_CROUCH_US,
    RR_KNEE_DEEP_CROUCH_US,

    RL_HIP_DEEP_CROUCH_US,
    RL_UPPER_DEEP_CROUCH_US,
    RL_KNEE_DEEP_CROUCH_US,

    FR_HIP_DEEP_CROUCH_US,
    FR_UPPER_DEEP_CROUCH_US,
    FR_KNEE_DEEP_CROUCH_US,

    FL_HIP_DEEP_CROUCH_US,
    FL_UPPER_DEEP_CROUCH_US,
    FL_KNEE_DEEP_CROUCH_US
};
/* ================================================================
 * Weight-shift poses
 * ================================================================ */

static const uint16_t shift_left_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_SHIFT_LEFT_US,
    RR_UPPER_SHIFT_LEFT_US,
    RR_KNEE_SHIFT_LEFT_US,

    RL_HIP_SHIFT_LEFT_US,
    RL_UPPER_SHIFT_LEFT_US,
    RL_KNEE_SHIFT_LEFT_US,

    FR_HIP_SHIFT_LEFT_US,
    FR_UPPER_SHIFT_LEFT_US,
    FR_KNEE_SHIFT_LEFT_US,

    FL_HIP_SHIFT_LEFT_US,
    FL_UPPER_SHIFT_LEFT_US,
    FL_KNEE_SHIFT_LEFT_US
};


static const uint16_t shift_right_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_SHIFT_RIGHT_US,
    RR_UPPER_SHIFT_RIGHT_US,
    RR_KNEE_SHIFT_RIGHT_US,

    RL_HIP_SHIFT_RIGHT_US,
    RL_UPPER_SHIFT_RIGHT_US,
    RL_KNEE_SHIFT_RIGHT_US,

    FR_HIP_SHIFT_RIGHT_US,
    FR_UPPER_SHIFT_RIGHT_US,
    FR_KNEE_SHIFT_RIGHT_US,

    FL_HIP_SHIFT_RIGHT_US,
    FL_UPPER_SHIFT_RIGHT_US,
    FL_KNEE_SHIFT_RIGHT_US
};


static const uint16_t shift_forward_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_SHIFT_FORWARD_US,
    RR_UPPER_SHIFT_FORWARD_US,
    RR_KNEE_SHIFT_FORWARD_US,

    RL_HIP_SHIFT_FORWARD_US,
    RL_UPPER_SHIFT_FORWARD_US,
    RL_KNEE_SHIFT_FORWARD_US,

    FR_HIP_SHIFT_FORWARD_US,
    FR_UPPER_SHIFT_FORWARD_US,
    FR_KNEE_SHIFT_FORWARD_US,

    FL_HIP_SHIFT_FORWARD_US,
    FL_UPPER_SHIFT_FORWARD_US,
    FL_KNEE_SHIFT_FORWARD_US
};


static const uint16_t shift_back_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_SHIFT_BACK_US,
    RR_UPPER_SHIFT_BACK_US,
    RR_KNEE_SHIFT_BACK_US,

    RL_HIP_SHIFT_BACK_US,
    RL_UPPER_SHIFT_BACK_US,
    RL_KNEE_SHIFT_BACK_US,

    FR_HIP_SHIFT_BACK_US,
    FR_UPPER_SHIFT_BACK_US,
    FR_KNEE_SHIFT_BACK_US,

    FL_HIP_SHIFT_BACK_US,
    FL_UPPER_SHIFT_BACK_US,
    FL_KNEE_SHIFT_BACK_US
};


/* ================================================================
 * Front-right leg lift pose
 * ================================================================ */

/* ================================================================
 * Front-right preparation and lift poses
 * ================================================================ */

static const uint16_t front_right_prep_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_PREP_FR_US,
    RR_UPPER_PREP_FR_US,
    RR_KNEE_PREP_FR_US,

    RL_HIP_PREP_FR_US,
    RL_UPPER_PREP_FR_US,
    RL_KNEE_PREP_FR_US,

    FR_HIP_PREP_FR_US,
    FR_UPPER_PREP_FR_US,
    FR_KNEE_PREP_FR_US,

    FL_HIP_PREP_FR_US,
    FL_UPPER_PREP_FR_US,
    FL_KNEE_PREP_FR_US
};


static const uint16_t front_right_lift_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_LIFT_FR_US,
    RR_UPPER_LIFT_FR_US,
    RR_KNEE_LIFT_FR_US,

    RL_HIP_LIFT_FR_US,
    RL_UPPER_LIFT_FR_US,
    RL_KNEE_LIFT_FR_US,

    FR_HIP_LIFT_FR_US,
    FR_UPPER_LIFT_FR_US,
    FR_KNEE_LIFT_FR_US,

    FL_HIP_LIFT_FR_US,
    FL_UPPER_LIFT_FR_US,
    FL_KNEE_LIFT_FR_US
};

/* ================================================================
 * Front-right swing calibration poses
 * ================================================================ */

static const uint16_t front_right_swing_low_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_SWING_FR_LOW_US,
    RR_UPPER_SWING_FR_LOW_US,
    RR_KNEE_SWING_FR_LOW_US,

    RL_HIP_SWING_FR_LOW_US,
    RL_UPPER_SWING_FR_LOW_US,
    RL_KNEE_SWING_FR_LOW_US,

    FR_HIP_SWING_FR_LOW_US,
    FR_UPPER_SWING_FR_LOW_US,
    FR_KNEE_SWING_FR_LOW_US,

    FL_HIP_SWING_FR_LOW_US,
    FL_UPPER_SWING_FR_LOW_US,
    FL_KNEE_SWING_FR_LOW_US
};


static const uint16_t front_right_swing_high_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_SWING_FR_HIGH_US,
    RR_UPPER_SWING_FR_HIGH_US,
    RR_KNEE_SWING_FR_HIGH_US,

    RL_HIP_SWING_FR_HIGH_US,
    RL_UPPER_SWING_FR_HIGH_US,
    RL_KNEE_SWING_FR_HIGH_US,

    FR_HIP_SWING_FR_HIGH_US,
    FR_UPPER_SWING_FR_HIGH_US,
    FR_KNEE_SWING_FR_HIGH_US,

    FL_HIP_SWING_FR_HIGH_US,
    FL_UPPER_SWING_FR_HIGH_US,
    FL_KNEE_SWING_FR_HIGH_US
};

/* ================================================================
 * Front-right calibrated forward-step poses
 * ================================================================ */

static const uint16_t front_right_swing_forward_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_SWING_FR_FORWARD_US,
    RR_UPPER_SWING_FR_FORWARD_US,
    RR_KNEE_SWING_FR_FORWARD_US,

    RL_HIP_SWING_FR_FORWARD_US,
    RL_UPPER_SWING_FR_FORWARD_US,
    RL_KNEE_SWING_FR_FORWARD_US,

    FR_HIP_SWING_FR_FORWARD_US,
    FR_UPPER_SWING_FR_FORWARD_US,
    FR_KNEE_SWING_FR_FORWARD_US,

    FL_HIP_SWING_FR_FORWARD_US,
    FL_UPPER_SWING_FR_FORWARD_US,
    FL_KNEE_SWING_FR_FORWARD_US
};


static const uint16_t front_right_place_forward_pose_us[ROBOT_SERVO_COUNT] =
{
    RR_HIP_PLACE_FR_FORWARD_US,
    RR_UPPER_PLACE_FR_FORWARD_US,
    RR_KNEE_PLACE_FR_FORWARD_US,

    RL_HIP_PLACE_FR_FORWARD_US,
    RL_UPPER_PLACE_FR_FORWARD_US,
    RL_KNEE_PLACE_FR_FORWARD_US,

    FR_HIP_PLACE_FR_FORWARD_US,
    FR_UPPER_PLACE_FR_FORWARD_US,
    FR_KNEE_PLACE_FR_FORWARD_US,

    FL_HIP_PLACE_FR_FORWARD_US,
    FL_UPPER_PLACE_FR_FORWARD_US,
    FL_KNEE_PLACE_FR_FORWARD_US
};

/* ================================================================
 * Current commanded positions
 * ================================================================ */

static uint16_t current_pose_us[ROBOT_SERVO_COUNT];

static uint8_t pose_tracking_initialized = 0U;

/* ================================================================
 * Internal helper functions
 * ================================================================ */

static int16_t Robot_FindChannelIndex(uint8_t channel)
{
    for (uint8_t index = 0U;
         index < ROBOT_SERVO_COUNT;
         index++)
    {
        if (robot_channels[index] == channel)
        {
            return (int16_t)index;
        }
    }

    return -1;
}


static HAL_StatusTypeDef Robot_GetLegChannels(
    RobotLeg_t leg,
    uint8_t *hip_channel,
    uint8_t *upper_channel,
    uint8_t *knee_channel
)
{
    if ((hip_channel == NULL) ||
        (upper_channel == NULL) ||
        (knee_channel == NULL))
    {
        return HAL_ERROR;
    }

    switch (leg)
    {
        case ROBOT_LEG_REAR_RIGHT:
            *hip_channel = RR_HIP_CHANNEL;
            *upper_channel = RR_UPPER_CHANNEL;
            *knee_channel = RR_KNEE_CHANNEL;
            break;

        case ROBOT_LEG_REAR_LEFT:
            *hip_channel = RL_HIP_CHANNEL;
            *upper_channel = RL_UPPER_CHANNEL;
            *knee_channel = RL_KNEE_CHANNEL;
            break;

        case ROBOT_LEG_FRONT_RIGHT:
            *hip_channel = FR_HIP_CHANNEL;
            *upper_channel = FR_UPPER_CHANNEL;
            *knee_channel = FR_KNEE_CHANNEL;
            break;

        case ROBOT_LEG_FRONT_LEFT:
            *hip_channel = FL_HIP_CHANNEL;
            *upper_channel = FL_UPPER_CHANNEL;
            *knee_channel = FL_KNEE_CHANNEL;
            break;

        default:
            return HAL_ERROR;
    }

    return HAL_OK;
}


static HAL_StatusTypeDef Robot_InitializeTracking(void)
{
    HAL_StatusTypeDef status;

    if (pose_tracking_initialized != 0U)
    {
        return HAL_OK;
    }

    for (uint8_t index = 0U;
         index < ROBOT_SERVO_COUNT;
         index++)
    {
        current_pose_us[index] = ROBOT_SERVO_START_US;

        status = PCA9685_SetServoPulseUS(
            robot_channels[index],
            current_pose_us[index]
        );

        if (status != HAL_OK)
        {
            return status;
        }
    }

    pose_tracking_initialized = 1U;

    HAL_Delay(500U);

    return HAL_OK;
}


static HAL_StatusTypeDef Robot_SetPoseImmediate(
    const uint16_t target_pose_us[ROBOT_SERVO_COUNT]
)
{
    HAL_StatusTypeDef status;

    if (target_pose_us == NULL)
    {
        return HAL_ERROR;
    }

    for (uint8_t index = 0U;
         index < ROBOT_SERVO_COUNT;
         index++)
    {
        status = PCA9685_SetServoPulseUS(
            robot_channels[index],
            target_pose_us[index]
        );

        if (status != HAL_OK)
        {
            return status;
        }

        current_pose_us[index] = target_pose_us[index];
    }

    pose_tracking_initialized = 1U;

    return HAL_OK;
}


static HAL_StatusTypeDef Robot_MoveToPoseSmooth(
    const uint16_t target_pose_us[ROBOT_SERVO_COUNT],
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    HAL_StatusTypeDef status;
    uint8_t all_finished;

    if (target_pose_us == NULL)
    {
        return HAL_ERROR;
    }

    if (step_us == 0U)
    {
        return HAL_ERROR;
    }

    status = Robot_InitializeTracking();

    if (status != HAL_OK)
    {
        return status;
    }

    do
    {
        all_finished = 1U;

        for (uint8_t index = 0U;
             index < ROBOT_SERVO_COUNT;
             index++)
        {
            uint16_t target_us = target_pose_us[index];

            if (current_pose_us[index] < target_us)
            {
                uint32_t next_value =
                    (uint32_t)current_pose_us[index] + step_us;

                if (next_value > target_us)
                {
                    next_value = target_us;
                }

                current_pose_us[index] = (uint16_t)next_value;
                all_finished = 0U;
            }
            else if (current_pose_us[index] > target_us)
            {
                if (current_pose_us[index] >
                    ((uint32_t)target_us + step_us))
                {
                    current_pose_us[index] -= step_us;
                }
                else
                {
                    current_pose_us[index] = target_us;
                }

                all_finished = 0U;
            }

            status = PCA9685_SetServoPulseUS(
                robot_channels[index],
                current_pose_us[index]
            );

            if (status != HAL_OK)
            {
                return status;
            }
        }

        if (all_finished == 0U)
        {
            HAL_Delay(step_delay_ms);
        }

    } while (all_finished == 0U);

    return HAL_OK;
}

/* ================================================================
 * Public pose functions
 * ================================================================ */

HAL_StatusTypeDef Robot_SetStandingPose(void)
{
    return Robot_SetPoseImmediate(standing_pose_us);
}


HAL_StatusTypeDef Robot_SetStandingPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        standing_pose_us,
        step_us,
        step_delay_ms
    );
}


HAL_StatusTypeDef Robot_SetReadyPose(void)
{
    return Robot_SetPoseImmediate(ready_pose_us);
}


HAL_StatusTypeDef Robot_SetReadyPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        ready_pose_us,
        step_us,
        step_delay_ms
    );
}


HAL_StatusTypeDef Robot_SetDeepCrouchPose(void)
{
    return Robot_SetPoseImmediate(deep_crouch_pose_us);
}


HAL_StatusTypeDef Robot_SetDeepCrouchPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        deep_crouch_pose_us,
        step_us,
        step_delay_ms
    );
}
HAL_StatusTypeDef Robot_SetShiftLeftPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        shift_left_pose_us,
        step_us,
        step_delay_ms
    );
}


HAL_StatusTypeDef Robot_SetShiftRightPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        shift_right_pose_us,
        step_us,
        step_delay_ms
    );
}


HAL_StatusTypeDef Robot_SetShiftForwardPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        shift_forward_pose_us,
        step_us,
        step_delay_ms
    );
}


HAL_StatusTypeDef Robot_SetShiftBackPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        shift_back_pose_us,
        step_us,
        step_delay_ms
    );
}


HAL_StatusTypeDef Robot_SetCenterPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        ready_pose_us,
        step_us,
        step_delay_ms
    );
}

HAL_StatusTypeDef Robot_SetLegPoseSmooth(
    RobotLeg_t leg,
    uint16_t hip_us,
    uint16_t upper_us,
    uint16_t knee_us,
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    HAL_StatusTypeDef status;
    uint8_t hip_channel;
    uint8_t upper_channel;
    uint8_t knee_channel;
    int16_t hip_index;
    int16_t upper_index;
    int16_t knee_index;
    uint16_t target_pose_us[ROBOT_SERVO_COUNT];

    if ((hip_us < ROBOT_SERVO_MIN_US) ||
        (hip_us > ROBOT_SERVO_MAX_US) ||
        (upper_us < ROBOT_SERVO_MIN_US) ||
        (upper_us > ROBOT_SERVO_MAX_US) ||
        (knee_us < ROBOT_SERVO_MIN_US) ||
        (knee_us > ROBOT_SERVO_MAX_US))
    {
        return HAL_ERROR;
    }

    if (step_us == 0U)
    {
        return HAL_ERROR;
    }

    status = Robot_InitializeTracking();

    if (status != HAL_OK)
    {
        return status;
    }

    status = Robot_GetLegChannels(
        leg,
        &hip_channel,
        &upper_channel,
        &knee_channel
    );

    if (status != HAL_OK)
    {
        return status;
    }

    hip_index = Robot_FindChannelIndex(hip_channel);
    upper_index = Robot_FindChannelIndex(upper_channel);
    knee_index = Robot_FindChannelIndex(knee_channel);

    if ((hip_index < 0) ||
        (upper_index < 0) ||
        (knee_index < 0))
    {
        return HAL_ERROR;
    }

    for (uint8_t index = 0U;
         index < ROBOT_SERVO_COUNT;
         index++)
    {
        target_pose_us[index] = current_pose_us[index];
    }

    target_pose_us[hip_index] = hip_us;
    target_pose_us[upper_index] = upper_us;
    target_pose_us[knee_index] = knee_us;

    return Robot_MoveToPoseSmooth(
        target_pose_us,
        step_us,
        step_delay_ms
    );
}

HAL_StatusTypeDef Robot_SetFrontRightPrepPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        front_right_prep_pose_us,
        step_us,
        step_delay_ms
    );
}
HAL_StatusTypeDef Robot_SetFrontRightLiftPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        front_right_lift_pose_us,
        step_us,
        step_delay_ms
    );
}


HAL_StatusTypeDef Robot_SetFrontRightPlacePoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    /*
     * Return from the lifted pose to the dedicated preparation
     * pose. This places the foot without dropping the entire body.
     */
    return Robot_MoveToPoseSmooth(
        front_right_prep_pose_us,
        step_us,
        step_delay_ms
    );
}

HAL_StatusTypeDef Robot_SetFrontRightSwingLowPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        front_right_swing_low_pose_us,
        step_us,
        step_delay_ms
    );
}


HAL_StatusTypeDef Robot_SetFrontRightSwingHighPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        front_right_swing_high_pose_us,
        step_us,
        step_delay_ms
    );
}

HAL_StatusTypeDef Robot_SetFrontRightSwingForwardPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        front_right_swing_forward_pose_us,
        step_us,
        step_delay_ms
    );
}


HAL_StatusTypeDef Robot_SetFrontRightPlaceForwardPoseSmooth(
    uint16_t step_us,
    uint32_t step_delay_ms
)
{
    return Robot_MoveToPoseSmooth(
        front_right_place_forward_pose_us,
        step_us,
        step_delay_ms
    );
}

HAL_StatusTypeDef Robot_SetServoPulseTracked(
    uint8_t channel,
    uint16_t pulse_us
)
{
    HAL_StatusTypeDef status;
    int16_t channel_index;

    if ((pulse_us < ROBOT_SERVO_MIN_US) ||
        (pulse_us > ROBOT_SERVO_MAX_US))
    {
        return HAL_ERROR;
    }

    status = PCA9685_SetServoPulseUS(channel, pulse_us);

    if (status != HAL_OK)
    {
        return status;
    }

    channel_index = Robot_FindChannelIndex(channel);

    if (channel_index >= 0)
    {
        current_pose_us[channel_index] = pulse_us;
        pose_tracking_initialized = 1U;
    }

    return HAL_OK;
}


HAL_StatusTypeDef Robot_GetServoPulseTracked(
    uint8_t channel,
    uint16_t *pulse_us
)
{
    int16_t channel_index;

    if (pulse_us == NULL)
    {
        return HAL_ERROR;
    }

    if (pose_tracking_initialized == 0U)
    {
        return HAL_ERROR;
    }

    channel_index = Robot_FindChannelIndex(channel);

    if (channel_index < 0)
    {
        return HAL_ERROR;
    }

    *pulse_us = current_pose_us[channel_index];

    return HAL_OK;
}


uint8_t Robot_IsServoChannel(uint8_t channel)
{
    return (Robot_FindChannelIndex(channel) >= 0) ? 1U : 0U;
}