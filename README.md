# Robot Dog

Embedded quadruped robot controller built around the STM32 NUCLEO-F767ZI.

## Project Status

The current firmware supports:

- Twelve-servo control through a PCA9685
- Smooth interpolated servo movement
- Standing, ready, and deep-crouch poses
- Body-weight shifting
- A calibrated front-right stepping sequence
- PCA9685 output-enable safety control
- BNO085 detection and hardware reset
- UART-based command interface
- Modular robot pose and gait software

## Hardware

- STM32 NUCLEO-F767ZI
- PCA9685 16-channel PWM controller
- Adafruit BNO085 IMU
- Twelve servos
- External regulated servo power supply
- Shared I2C communication bus

## Software Architecture

```text
Core/Src/main.c
    System initialization
    UART command processing
    Hardware safety controls

Core/Src/robot_pose.c
    Servo tracking
    Smooth pose interpolation
    Robot body poses
    Individual leg positions

Core/Src/robot_gait.c
    Leg-step sequencing
    Future walking-gait implementation

Core/Src/pca9685.c
    PCA9685 PWM driver

Core/Src/bno085.c
    BNO085 detection and reset support
Servo Channel Map
Channel    Joint
0    Rear-right hip
1    Rear-right upper joint
2    Rear-right knee
4    Rear-left hip
5    Rear-left upper joint
6    Rear-left knee
8    Front-right hip
9    Front-right upper joint
10    Front-right knee
12    Front-left hip
13    Front-left upper joint
14    Front-left knee
Known-Good Front-Right Step

The calibrated final front-right forward placement is:

Channel    Pulse Width
CH8    1200 us
CH9    1850 us
CH10    2000 us
Serial Configuration
Baud rate: 115200
Line ending: CRLF
Current Serial Commands
stand
ready
deep
center
left
right
forward
back
lift_fr
swing_fr_low
swing_fr_high
swing_fr_forward
place_fr
place_fr_forward
step_fr
recover_fr
status
map
help
imu_status
imu_reset
servos_off
servos_on

Manual servo commands use:

channel pulse_us

Example:

9 1850
Repository Structure
Core/          Application source code and headers
Drivers/       STM32 HAL and CMSIS drivers
Startup/       STM32 startup assembly
.vscode/       Build, flash, and task scripts
docs/          Engineering documentation
hardware/      Hardware design and wiring material
scripts/       Development and automation scripts
tests/         Future firmware and hardware tests
Development Roadmap
Add a generic single-leg motion engine
Calibrate the front-left leg
Calibrate the rear-right leg
Calibrate the rear-left leg
Implement one complete static crawl cycle
Implement multi-step forward walking
Enable BNO085 quaternion output
Monitor roll, pitch, and yaw
Add proportional body-level correction
Add closed-loop stabilization
