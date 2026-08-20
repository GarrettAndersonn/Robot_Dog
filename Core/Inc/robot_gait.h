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
/*
 * Experimental front-left support and lift test.
 *
 * Sequence:
 * 1. Shift body weight to the right
 * 2. Allow the chassis to settle
 * 3. Lift only the front-left leg
 *
 * This is not yet a complete front-left step.
 */
HAL_StatusTypeDef Robot_GaitTestFrontLeftLift(void);

/*
 * Experimental front-left support, lift, and forward-swing test.
 *
 * Sequence:
 * 1. Shift body weight to the right
 * 2. Lift front-left leg
 * 3. Swing front-left leg forward
 *
 * This is not yet a complete front-left step.
 */
HAL_StatusTypeDef Robot_GaitTestFrontLeftSwing(void);

/*
 * Experimental complete front-left step.
 *
 * Sequence:
 * 1. Shift body weight right
 * 2. Lift front-left leg
 * 3. Swing front-left leg forward
 * 4. Place front-left foot forward
 */
HAL_StatusTypeDef Robot_GaitTestFrontLeftStep(void);

#endif /* INC_ROBOT_GAIT_H_ */