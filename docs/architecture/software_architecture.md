# Software Architecture

## Overview

The Robot Dog firmware is divided into hardware-driver, pose-control, gait-control, and application layers.

## Application Layer

### `Core/Src/main.c`

Responsibilities:

- STM32 hardware initialization
- Safe startup sequencing
- UART command processing
- I2C device scanning
- BNO085 status commands
- PCA9685 output-enable commands
- Calling the pose and gait layers

## Gait Layer

### `Core/Src/robot_gait.c`

Responsibilities:

- Sequencing leg lift, swing, and placement phases
- Front-right step execution
- Front-right recovery
- Future four-leg crawl gait
- Future turning and reverse gait logic

## Pose Layer

### `Core/Src/robot_pose.c`

Responsibilities:

- Storing robot poses
- Tracking commanded servo positions
- Smooth interpolation between poses
- Standing, ready, and crouch poses
- Body-weight shifts
- Single-leg pose control

## Hardware Drivers

### `Core/Src/pca9685.c`

Responsibilities:

- PCA9685 initialization
- PWM frequency configuration
- Servo pulse-width conversion
- Individual servo output control

### `Core/Src/bno085.c`

Current responsibilities:

- Hardware reset
- I2C address detection
- Interrupt-state checking

Future responsibilities:

- SHTP packet communication
- Quaternion reports
- Roll, pitch, and yaw conversion
- Calibration status
- Stabilization feedback

## Safety Behavior

The PCA9685 OE line is held high during startup. This disables the physical servo PWM outputs while the STM32 initializes the I2C bus, BNO085, PCA9685, and initial standing pose.

After initialization succeeds, the firmware drives OE low and enables servo outputs.
