#ifndef INC_ROBOT_GAIT_H_
#define INC_ROBOT_GAIT_H_

#include "main.h"
#include <stdint.h>

/*
 * Execute the fully calibrated front-right step.
 *
 * Sequence:
 * 1. Lift front-right foot
 * 2. Swing front-right foot forward
 * 3. Place front-right foot forward
 */
HAL_StatusTypeDef Robot_GaitStepFrontRight(void);

/*
 * Recover the front-right foot to its normal ready position.
 */
HAL_StatusTypeDef Robot_GaitRecoverFrontRight(void);

/*
 * Return the complete robot to the centered ready pose.
 */
HAL_StatusTypeDef Robot_GaitCenter(void);

#endif /* INC_ROBOT_GAIT_H_ */