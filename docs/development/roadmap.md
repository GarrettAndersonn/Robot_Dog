# Development Roadmap

## Completed

- STM32 NUCLEO-F767ZI firmware project
- PCA9685 communication
- Twelve-servo channel map
- Servo pulse limits
- Smooth pose interpolation
- Standing pose
- Ready pose
- Deep crouch pose
- Body-weight shifts
- Front-right lift
- Front-right swing
- Front-right placement
- Front-right complete step
- Front-right recovery
- PCA9685 OE safety control
- BNO085 I2C detection
- BNO085 hardware reset
- UART command interface
- GitHub repository

## Current Development

- Generic single-leg motion engine
- Front-left leg calibration

## Next Development Stages

1. Verify the generic front-right leg engine
2. Calibrate front-left lift values
3. Calibrate front-left forward swing values
4. Calibrate front-left placement values
5. Calibrate rear-right leg
6. Calibrate rear-left leg
7. Implement a one-cycle static crawl gait
8. Implement one-step and two-step walking commands
9. Enable BNO085 SHTP reports
10. Read quaternion data
11. Convert quaternion data into roll, pitch, and yaw
12. Log orientation during walking
13. Add body-level correction
14. Add PID stabilization
15. Implement turning
16. Implement reverse walking
