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
HAL_StatusTypeDef Robot_GaitTestFrontLeftStep(void);

/*
 * Experimental rear-right support and lift test.
 *
 * Sequence:
 * 1. Shift body weight left
 * 2. Allow chassis to settle
 * 3. Lift only rear-right leg
 */
HAL_StatusTypeDef Robot_GaitTestRearRightLift(void);

/*
 * Rear-right support/lift test.
 */
HAL_StatusTypeDef Robot_GaitTestRearRightLift(void);

/*
 * Rear-right support, lift, and forward-swing test.
 */
HAL_StatusTypeDef Robot_GaitTestRearRightSwing(void);

/*
 * Complete verified rear-right test step.
 *
 * Sequence:
 * 1. Establish RR support pose
 * 2. Lift RR
 * 3. Swing RR forward
 * 4. Place RR forward
 */
HAL_StatusTypeDef Robot_GaitTestRearRightStep(void);

/*
 * Rear-left verified support and lift test.
 *
 * Sequence:
 * 1. Start from ready
 * 2. Establish RR support
 * 3. Establish FR support
 * 4. Establish FL support
 * 5. Lift RL
 */
HAL_StatusTypeDef Robot_GaitTestRearLeftLift(void);

/*
 * Complete rear-left test step.
 *
 * Sequence:
 * 1. Establish verified RL support pose
 * 2. Lift RL
 * 3. Swing RL forward
 * 4. Place RL forward
 */
HAL_StatusTypeDef Robot_GaitTestRearLeftStep(void);

#endif /* INC_ROBOT_GAIT_H_ */