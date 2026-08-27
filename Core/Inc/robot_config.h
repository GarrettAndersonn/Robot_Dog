#ifndef INC_ROBOT_CONFIG_H_
#define INC_ROBOT_CONFIG_H_

#include <stdint.h>

/* ================================================================
 * Robot-wide servo configuration
 * ================================================================ */

#define ROBOT_SERVO_COUNT              12U
#define ROBOT_SERVO_FREQUENCY_HZ       50.0f

#define ROBOT_SERVO_MIN_US             500U
#define ROBOT_SERVO_MAX_US             2500U

#define ROBOT_SERVO_START_US           1500U

#define ROBOT_DEFAULT_STEP_US          5U
#define ROBOT_DEFAULT_STEP_DELAY_MS    20U

#define ROBOT_FAST_STEP_US             10U
#define ROBOT_FAST_STEP_DELAY_MS       15U

/* ================================================================
 * PCA9685 channel assignments
 * ================================================================ */

/* Rear-right */
#define RR_HIP_CHANNEL                 0U
#define RR_UPPER_CHANNEL               1U
#define RR_KNEE_CHANNEL                2U

/* Rear-left */
#define RL_HIP_CHANNEL                 4U
#define RL_UPPER_CHANNEL               5U
#define RL_KNEE_CHANNEL                6U

/* Front-right */
#define FR_HIP_CHANNEL                 8U
#define FR_UPPER_CHANNEL               9U
#define FR_KNEE_CHANNEL                10U

/* Front-left */
#define FL_HIP_CHANNEL                 12U
#define FL_UPPER_CHANNEL               13U
#define FL_KNEE_CHANNEL                14U

/* ================================================================
 * Standing pose
 * ================================================================ */

/* Rear-right */
#define RR_HIP_STAND_US                1725U
#define RR_UPPER_STAND_US              1600U
#define RR_KNEE_STAND_US               1900U

/* Rear-left */
#define RL_HIP_STAND_US                1370U
#define RL_UPPER_STAND_US              1400U
#define RL_KNEE_STAND_US               1350U

/* Front-right */
#define FR_HIP_STAND_US                1000U
#define FR_UPPER_STAND_US              1700U
#define FR_KNEE_STAND_US               1800U

/* Front-left */
#define FL_HIP_STAND_US                1200U
#define FL_UPPER_STAND_US              1100U
#define FL_KNEE_STAND_US               1450U

/* ================================================================
 * Ready pose
 * ================================================================ */

/* Rear-right */
#define RR_HIP_READY_US                1725U
#define RR_UPPER_READY_US              2000U
#define RR_KNEE_READY_US               1300U

/* Rear-left */
#define RL_HIP_READY_US                1370U
#define RL_UPPER_READY_US              1000U
#define RL_KNEE_READY_US               1800U

/* Front-right */
#define FR_HIP_READY_US                1000U
#define FR_UPPER_READY_US              2000U
#define FR_KNEE_READY_US               1400U

/* Front-left */
#define FL_HIP_READY_US                1200U
#define FL_UPPER_READY_US              1000U
#define FL_KNEE_READY_US               1600U

/* ================================================================
 * Deep crouch pose
 * ================================================================ */

/* Rear-right */
#define RR_HIP_DEEP_CROUCH_US          1725U
#define RR_UPPER_DEEP_CROUCH_US        2000U
#define RR_KNEE_DEEP_CROUCH_US         1000U

/* Rear-left */
#define RL_HIP_DEEP_CROUCH_US          1370U
#define RL_UPPER_DEEP_CROUCH_US        1000U
#define RL_KNEE_DEEP_CROUCH_US         2000U

/* Front-right */
#define FR_HIP_DEEP_CROUCH_US          1000U
#define FR_UPPER_DEEP_CROUCH_US        2000U
#define FR_KNEE_DEEP_CROUCH_US         1000U

/* Front-left */
#define FL_HIP_DEEP_CROUCH_US          1200U
#define FL_UPPER_DEEP_CROUCH_US        1000U
#define FL_KNEE_DEEP_CROUCH_US         2000U

/* ================================================================
 * Body shifting
 * ================================================================ */

#define ROBOT_SHIFT_AMOUNT_US          200U

/* Shift left */
#define RR_HIP_SHIFT_LEFT_US           RR_HIP_READY_US
#define RR_UPPER_SHIFT_LEFT_US         RR_UPPER_READY_US
#define RR_KNEE_SHIFT_LEFT_US          \
    (RR_KNEE_READY_US + ROBOT_SHIFT_AMOUNT_US)

#define RL_HIP_SHIFT_LEFT_US           RL_HIP_READY_US
#define RL_UPPER_SHIFT_LEFT_US         RL_UPPER_READY_US
#define RL_KNEE_SHIFT_LEFT_US          \
    (RL_KNEE_READY_US + ROBOT_SHIFT_AMOUNT_US)

#define FR_HIP_SHIFT_LEFT_US           FR_HIP_READY_US
#define FR_UPPER_SHIFT_LEFT_US         FR_UPPER_READY_US
#define FR_KNEE_SHIFT_LEFT_US          \
    (FR_KNEE_READY_US + ROBOT_SHIFT_AMOUNT_US)

#define FL_HIP_SHIFT_LEFT_US           FL_HIP_READY_US
#define FL_UPPER_SHIFT_LEFT_US         FL_UPPER_READY_US
#define FL_KNEE_SHIFT_LEFT_US          \
    (FL_KNEE_READY_US + ROBOT_SHIFT_AMOUNT_US)

/* Shift right */
#define RR_HIP_SHIFT_RIGHT_US          RR_HIP_READY_US
#define RR_UPPER_SHIFT_RIGHT_US        RR_UPPER_READY_US
#define RR_KNEE_SHIFT_RIGHT_US         \
    (RR_KNEE_READY_US - ROBOT_SHIFT_AMOUNT_US)

#define RL_HIP_SHIFT_RIGHT_US          RL_HIP_READY_US
#define RL_UPPER_SHIFT_RIGHT_US        RL_UPPER_READY_US
#define RL_KNEE_SHIFT_RIGHT_US         \
    (RL_KNEE_READY_US - ROBOT_SHIFT_AMOUNT_US)

#define FR_HIP_SHIFT_RIGHT_US          FR_HIP_READY_US
#define FR_UPPER_SHIFT_RIGHT_US        FR_UPPER_READY_US
#define FR_KNEE_SHIFT_RIGHT_US         \
    (FR_KNEE_READY_US - ROBOT_SHIFT_AMOUNT_US)

#define FL_HIP_SHIFT_RIGHT_US          FL_HIP_READY_US
#define FL_UPPER_SHIFT_RIGHT_US        FL_UPPER_READY_US
#define FL_KNEE_SHIFT_RIGHT_US         \
    (FL_KNEE_READY_US - ROBOT_SHIFT_AMOUNT_US)

/* Shift forward */
#define RR_HIP_SHIFT_FORWARD_US        RR_HIP_READY_US
#define RR_UPPER_SHIFT_FORWARD_US      RR_UPPER_READY_US
#define RR_KNEE_SHIFT_FORWARD_US       \
    (RR_KNEE_READY_US + ROBOT_SHIFT_AMOUNT_US)

#define RL_HIP_SHIFT_FORWARD_US        RL_HIP_READY_US
#define RL_UPPER_SHIFT_FORWARD_US      RL_UPPER_READY_US
#define RL_KNEE_SHIFT_FORWARD_US       \
    (RL_KNEE_READY_US - ROBOT_SHIFT_AMOUNT_US)

#define FR_HIP_SHIFT_FORWARD_US        FR_HIP_READY_US
#define FR_UPPER_SHIFT_FORWARD_US      FR_UPPER_READY_US
#define FR_KNEE_SHIFT_FORWARD_US       \
    (FR_KNEE_READY_US - ROBOT_SHIFT_AMOUNT_US)

#define FL_HIP_SHIFT_FORWARD_US        FL_HIP_READY_US
#define FL_UPPER_SHIFT_FORWARD_US      FL_UPPER_READY_US
#define FL_KNEE_SHIFT_FORWARD_US       \
    (FL_KNEE_READY_US + ROBOT_SHIFT_AMOUNT_US)

/* Shift backward */
#define RR_HIP_SHIFT_BACK_US           RR_HIP_READY_US
#define RR_UPPER_SHIFT_BACK_US         RR_UPPER_READY_US
#define RR_KNEE_SHIFT_BACK_US          \
    (RR_KNEE_READY_US - ROBOT_SHIFT_AMOUNT_US)

#define RL_HIP_SHIFT_BACK_US           RL_HIP_READY_US
#define RL_UPPER_SHIFT_BACK_US         RL_UPPER_READY_US
#define RL_KNEE_SHIFT_BACK_US          \
    (RL_KNEE_READY_US + ROBOT_SHIFT_AMOUNT_US)

#define FR_HIP_SHIFT_BACK_US           FR_HIP_READY_US
#define FR_UPPER_SHIFT_BACK_US         FR_UPPER_READY_US
#define FR_KNEE_SHIFT_BACK_US          \
    (FR_KNEE_READY_US + ROBOT_SHIFT_AMOUNT_US)

#define FL_HIP_SHIFT_BACK_US           FL_HIP_READY_US
#define FL_UPPER_SHIFT_BACK_US         FL_UPPER_READY_US
#define FL_KNEE_SHIFT_BACK_US          \
    (FL_KNEE_READY_US - ROBOT_SHIFT_AMOUNT_US)

/* ================================================================
 * Front-right normal placement pose
 * ================================================================ */

/* Supporting legs remain at ready */
#define RR_HIP_PREP_FR_US              RR_HIP_READY_US
#define RR_UPPER_PREP_FR_US            RR_UPPER_READY_US
#define RR_KNEE_PREP_FR_US             RR_KNEE_READY_US

#define RL_HIP_PREP_FR_US              RL_HIP_READY_US
#define RL_UPPER_PREP_FR_US            RL_UPPER_READY_US
#define RL_KNEE_PREP_FR_US             RL_KNEE_READY_US

/* Front-right planted position */
#define FR_HIP_PREP_FR_US              FR_HIP_READY_US
#define FR_UPPER_PREP_FR_US            FR_UPPER_READY_US
#define FR_KNEE_PREP_FR_US             1550U

#define FL_HIP_PREP_FR_US              FL_HIP_READY_US
#define FL_UPPER_PREP_FR_US            FL_UPPER_READY_US
#define FL_KNEE_PREP_FR_US             FL_KNEE_READY_US

/* ================================================================
 * Front-right lifted pose
 * ================================================================ */

#define RR_HIP_LIFT_FR_US              RR_HIP_READY_US
#define RR_UPPER_LIFT_FR_US            RR_UPPER_READY_US
#define RR_KNEE_LIFT_FR_US             RR_KNEE_READY_US

#define RL_HIP_LIFT_FR_US              RL_HIP_READY_US
#define RL_UPPER_LIFT_FR_US            RL_UPPER_READY_US
#define RL_KNEE_LIFT_FR_US             RL_KNEE_READY_US

#define FR_HIP_LIFT_FR_US              FR_HIP_READY_US
#define FR_UPPER_LIFT_FR_US            1800U
#define FR_KNEE_LIFT_FR_US             800U

#define FL_HIP_LIFT_FR_US              FL_HIP_READY_US
#define FL_UPPER_LIFT_FR_US            FL_UPPER_READY_US
#define FL_KNEE_LIFT_FR_US             FL_KNEE_READY_US

/* ================================================================
 * Front-right swing calibration poses
 * ================================================================ */

#define FR_UPPER_SWING_LOW_US          1500U
#define FR_UPPER_SWING_HIGH_US         2350U

/* Low swing */
#define RR_HIP_SWING_FR_LOW_US         RR_HIP_READY_US
#define RR_UPPER_SWING_FR_LOW_US       RR_UPPER_READY_US
#define RR_KNEE_SWING_FR_LOW_US        RR_KNEE_READY_US

#define RL_HIP_SWING_FR_LOW_US         RL_HIP_READY_US
#define RL_UPPER_SWING_FR_LOW_US       RL_UPPER_READY_US
#define RL_KNEE_SWING_FR_LOW_US        RL_KNEE_READY_US

#define FR_HIP_SWING_FR_LOW_US         FR_HIP_LIFT_FR_US
#define FR_UPPER_SWING_FR_LOW_US       FR_UPPER_SWING_LOW_US
#define FR_KNEE_SWING_FR_LOW_US        FR_KNEE_LIFT_FR_US

#define FL_HIP_SWING_FR_LOW_US         FL_HIP_READY_US
#define FL_UPPER_SWING_FR_LOW_US       FL_UPPER_READY_US
#define FL_KNEE_SWING_FR_LOW_US        FL_KNEE_READY_US

/* High swing */
#define RR_HIP_SWING_FR_HIGH_US        RR_HIP_READY_US
#define RR_UPPER_SWING_FR_HIGH_US      RR_UPPER_READY_US
#define RR_KNEE_SWING_FR_HIGH_US       RR_KNEE_READY_US

#define RL_HIP_SWING_FR_HIGH_US        RL_HIP_READY_US
#define RL_UPPER_SWING_FR_HIGH_US      RL_UPPER_READY_US
#define RL_KNEE_SWING_FR_HIGH_US       RL_KNEE_READY_US

#define FR_HIP_SWING_FR_HIGH_US        FR_HIP_LIFT_FR_US
#define FR_UPPER_SWING_FR_HIGH_US      FR_UPPER_SWING_HIGH_US
#define FR_KNEE_SWING_FR_HIGH_US       FR_KNEE_LIFT_FR_US

#define FL_HIP_SWING_FR_HIGH_US        FL_HIP_READY_US
#define FL_UPPER_SWING_FR_HIGH_US      FL_UPPER_READY_US
#define FL_KNEE_SWING_FR_HIGH_US       FL_KNEE_READY_US

/* ================================================================
 * Calibrated front-right forward swing pose
 * ================================================================ */

/* Supporting legs remain at ready */
#define RR_HIP_SWING_FR_FORWARD_US     RR_HIP_READY_US
#define RR_UPPER_SWING_FR_FORWARD_US   RR_UPPER_READY_US
#define RR_KNEE_SWING_FR_FORWARD_US    RR_KNEE_READY_US

#define RL_HIP_SWING_FR_FORWARD_US     RL_HIP_READY_US
#define RL_UPPER_SWING_FR_FORWARD_US   RL_UPPER_READY_US
#define RL_KNEE_SWING_FR_FORWARD_US    RL_KNEE_READY_US

/* Front-right foot moves forward while raised */
#define FR_HIP_SWING_FR_FORWARD_US     FR_HIP_READY_US
#define FR_UPPER_SWING_FR_FORWARD_US   2350U
#define FR_KNEE_SWING_FR_FORWARD_US    850U

#define FL_HIP_SWING_FR_FORWARD_US     FL_HIP_READY_US
#define FL_UPPER_SWING_FR_FORWARD_US   FL_UPPER_READY_US
#define FL_KNEE_SWING_FR_FORWARD_US    FL_KNEE_READY_US

/* ================================================================
 * Calibrated front-right forward placement pose
 * ================================================================ */

/* Supporting legs remain at ready */
#define RR_HIP_PLACE_FR_FORWARD_US     RR_HIP_READY_US
#define RR_UPPER_PLACE_FR_FORWARD_US   RR_UPPER_READY_US
#define RR_KNEE_PLACE_FR_FORWARD_US    RR_KNEE_READY_US

#define RL_HIP_PLACE_FR_FORWARD_US     RL_HIP_READY_US
#define RL_UPPER_PLACE_FR_FORWARD_US   RL_UPPER_READY_US
#define RL_KNEE_PLACE_FR_FORWARD_US    RL_KNEE_READY_US

/* Front-right foot lowers at its forward location */
#define FR_HIP_PLACE_FR_FORWARD_US     1200U
#define FR_UPPER_PLACE_FR_FORWARD_US   1850U
#define FR_KNEE_PLACE_FR_FORWARD_US    2000U

#define FL_HIP_PLACE_FR_FORWARD_US     FL_HIP_READY_US
#define FL_UPPER_PLACE_FR_FORWARD_US   FL_UPPER_READY_US
#define FL_KNEE_PLACE_FR_FORWARD_US    FL_KNEE_READY_US

/* ================================================================
 * Front-left mirrored gait TEST values
 * ================================================================
 *
 * IMPORTANT:
 * These values are derived by mirroring the physically verified
 * front-right gait deltas around the front-left ready pose.
 *
 * They are TEST values only until physically verified.
 *
 * Front-left ready:
 *   CH12 hip   = 1200 us
 *   CH13 upper = 1000 us
 *   CH14 knee  = 1600 us
 */

/* ------------------------------------------------
 * Front-left lift candidate
 *
 * Mirrored from FR lift:
 *   hip delta   =    0 us
 *   upper delta = +200 us
 *   knee delta  = +600 us
 * ------------------------------------------------ */
#define FL_HIP_LIFT_TEST_US            1200U
#define FL_UPPER_LIFT_TEST_US          1200U
#define FL_KNEE_LIFT_TEST_US           2200U

/* ------------------------------------------------
 * Front-left forward-swing candidate
 *
 * Mirrored from FR lift -> forward-swing movement.
 * ------------------------------------------------ */
#define FL_HIP_SWING_FORWARD_TEST_US   1200U
#define FL_UPPER_SWING_FORWARD_TEST_US 650U
#define FL_KNEE_SWING_FORWARD_TEST_US  2150U

/* ------------------------------------------------
 * Front-left forward-placement candidate
 *
 * Mirrored from the verified FR forward-placement
 * displacement relative to that leg's ready pose.
 * ------------------------------------------------ */
#define FL_HIP_PLACE_FORWARD_TEST_US   1000U
#define FL_UPPER_PLACE_FORWARD_TEST_US 1150U
#define FL_KNEE_PLACE_FORWARD_TEST_US  1000U
/* ================================================================
 * Rear-right gait TEST values
 * ================================================================
 *
 * These values are provisional starting points derived from the
 * verified front-leg gait patterns and the physically measured
 * rear-right servo directions.
 *
 * Rear-right ready:
 *   CH0 hip   = 1725 us
 *   CH1 upper = 2000 us
 *   CH2 knee  = 1300 us
 *
 * IMPORTANT:
 * These are TEST values only until physically verified.
 */

/* Rear-right lift candidate */
#define RR_HIP_LIFT_TEST_US            1725U
#define RR_UPPER_LIFT_TEST_US          2200U
#define RR_KNEE_LIFT_TEST_US           1100U

/* Rear-right forward-swing candidate */
#define RR_HIP_SWING_FORWARD_TEST_US   1725U
#define RR_UPPER_SWING_FORWARD_TEST_US 2350U
#define RR_KNEE_SWING_FORWARD_TEST_US  750U

/* Rear-right forward-placement candidate */
#define RR_HIP_PLACE_FORWARD_TEST_US   1925U
#define RR_UPPER_PLACE_FORWARD_TEST_US 1850U
#define RR_KNEE_PLACE_FORWARD_TEST_US  1900U

/* ================================================================
 * Rear-right support/preparation TEST values
 * ================================================================
 *
 * Goal:
 * Unload the rear-right leg before lifting it.
 *
 * Starting point is the existing LEFT weight-shift pose.
 * Additional small changes bias the front support legs so the
 * body is carried farther away from the rear-right corner.
 *
 * IMPORTANT:
 * These are experimental support values only.
 */

/*
 * Front-right support adjustment.
 *
 * Keep hip and upper joint at the existing left-shift values.
 * Extend the front-right knee slightly farther than the normal
 * left-shift position.
 */
#define FR_HIP_PREP_RR_TEST_US         FR_HIP_SHIFT_LEFT_US
#define FR_UPPER_PREP_RR_TEST_US       FR_UPPER_SHIFT_LEFT_US
#define FR_KNEE_PREP_RR_TEST_US        1700U

/*
 * Front-left support adjustment.
 *
 * Your physical mapping showed:
 *   CH12 lower = outward
 *   CH13 lower = forward
 *
 * Therefore use only small changes from the left-shift support
 * position so FL moves slightly outward and forward.
 */
#define FL_HIP_PREP_RR_TEST_US         1150U
#define FL_UPPER_PREP_RR_TEST_US       950U
#define FL_KNEE_PREP_RR_TEST_US        FL_KNEE_SHIFT_LEFT_US

/* ================================================================
 * Rear-right verified support and lift pose
 * ================================================================ */

/* Rear-left support during RR lift */
#define RL_HIP_SUPPORT_RR_US           1370U
#define RL_UPPER_SUPPORT_RR_US         1300U
#define RL_KNEE_SUPPORT_RR_US          1600U

/* Front-right support during RR lift */
#define FR_HIP_SUPPORT_RR_US           1200U
#define FR_UPPER_SUPPORT_RR_US         1700U
#define FR_KNEE_SUPPORT_RR_US          1700U

/* Front-left support during RR lift */
#define FL_HIP_SUPPORT_RR_US           1100U
#define FL_UPPER_SUPPORT_RR_US         950U
#define FL_KNEE_SUPPORT_RR_US          1200U

/* Rear-right verified lift */
#define RR_HIP_LIFT_RR_US              1725U
#define RR_UPPER_LIFT_RR_US            2200U
#define RR_KNEE_LIFT_RR_US             700U

/* ================================================================
 * Rear-right verified support, lift, and forward-swing values
 * ================================================================
 *
 * These values were physically verified on the robot.
 *
 * IMPORTANT:
 * These values are specific to the RR gait sequence.
 * They do not replace standing or ready calibration.
 */

/* ------------------------------------------------
 * Rear-left support during RR motion
 * ------------------------------------------------ */
#define RL_HIP_SUPPORT_RR_US           1370U
#define RL_UPPER_SUPPORT_RR_US         1300U
#define RL_KNEE_SUPPORT_RR_US          1600U

/* ------------------------------------------------
 * Front-right support during RR motion
 * ------------------------------------------------ */
#define FR_HIP_SUPPORT_RR_US           1200U
#define FR_UPPER_SUPPORT_RR_US         1700U
#define FR_KNEE_SUPPORT_RR_US          1700U

/* ------------------------------------------------
 * Front-left support during RR motion
 * ------------------------------------------------ */
#define FL_HIP_SUPPORT_RR_US           1100U
#define FL_UPPER_SUPPORT_RR_US         950U
#define FL_KNEE_SUPPORT_RR_US          1200U

/* ------------------------------------------------
 * Rear-right verified lifted position
 * ------------------------------------------------ */
#define RR_HIP_LIFT_RR_US              1725U
#define RR_UPPER_LIFT_RR_US            2200U
#define RR_KNEE_LIFT_RR_US             700U

/* ------------------------------------------------
 * Rear-right verified forward-swing position
 * ------------------------------------------------
 *
 * CH1 = 2500 us was physically verified.
 * This is also the configured maximum pulse value,
 * so do not increase it further.
 */
#define RR_HIP_SWING_RR_FORWARD_US     1725U
#define RR_UPPER_SWING_RR_FORWARD_US   2500U
#define RR_KNEE_SWING_RR_FORWARD_US    700U

/* ------------------------------------------------
 * Rear-right verified forward placement position
 * ------------------------------------------------
 *
 * Physically verified final planted RR position.
 *
 * This position was experimentally determined after
 * the verified RR forward swing.
 */
#define RR_HIP_PLACE_RR_FORWARD_US     1800U
#define RR_UPPER_PLACE_RR_FORWARD_US   2100U
#define RR_KNEE_PLACE_RR_FORWARD_US    1700U

/* ================================================================
 * Rear-left verified support and lift pose
 * ================================================================
 *
 * Physically verified configuration that allows the rear-left
 * leg to lift while the robot supports its own weight.
 *
 * IMPORTANT:
 * These values are specific to the RL gait sequence.
 * They do NOT replace standing or ready calibration.
 */

/* ------------------------------------------------
 * Rear-right support during RL lift
 * ------------------------------------------------ */
#define RR_HIP_SUPPORT_RL_US           1800U
#define RR_UPPER_SUPPORT_RL_US         2000U
#define RR_KNEE_SUPPORT_RL_US          1100U

/* ------------------------------------------------
 * Front-right support during RL lift
 * ------------------------------------------------ */
#define FR_HIP_SUPPORT_RL_US           1200U
#define FR_UPPER_SUPPORT_RL_US         2000U
#define FR_KNEE_SUPPORT_RL_US          1600U

/* ------------------------------------------------
 * Front-left support during RL lift
 * ------------------------------------------------ */
#define FL_HIP_SUPPORT_RL_US           1200U
#define FL_UPPER_SUPPORT_RL_US         1100U
#define FL_KNEE_SUPPORT_RL_US          1600U

/* ------------------------------------------------
 * Rear-left verified lifted position
 * ------------------------------------------------ */
#define RL_HIP_LIFT_RL_US              1370U
#define RL_UPPER_LIFT_RL_US            750U
#define RL_KNEE_LIFT_RL_US             2300U

/* ------------------------------------------------
 * Rear-left verified forward swing position
 * ------------------------------------------------ */
#define RL_HIP_SWING_RL_FORWARD_US     1370U
#define RL_UPPER_SWING_RL_FORWARD_US   800U
#define RL_KNEE_SWING_RL_FORWARD_US    2300U

/* ------------------------------------------------
 * Rear-left verified forward placement position
 * ------------------------------------------------ */
#define RL_HIP_PLACE_RL_FORWARD_US     1370U
#define RL_UPPER_PLACE_RL_FORWARD_US   800U
#define RL_KNEE_PLACE_RL_FORWARD_US    1700U

#endif /* INC_ROBOT_CONFIG_H_ */
