# Robot Dog Wiring

## I2C Bus

The PCA9685 and BNO085 share the STM32 I2C1 bus.

| NUCLEO Pin | Function | Device Connection |
|---|---|---|
| PB8 | I2C1 SCL | PCA9685 SCL and BNO085 SCL |
| PB9 | I2C1 SDA | PCA9685 SDA and BNO085 SDA |
| PB3 | GPIO output | PCA9685 OE |
| PB4 | GPIO input | BNO085 INT |
| PB5 | GPIO output | BNO085 RST |

## I2C Addresses

| Device | Address |
|---|---:|
| PCA9685 | 0x40 |
| BNO085 | 0x4A |

## PCA9685 Connections

| PCA9685 Pin | Connection |
|---|---|
| GND | Common system ground |
| OE | STM32 PB3 |
| SCL | STM32 PB8 |
| SDA | STM32 PB9 |
| VCC | 3.3 V logic power |
| V+ | External regulated servo power |

## BNO085 Connections

| BNO085 Pin | Connection |
|---|---|
| VIN | 3.3 V |
| 3Vo | Not connected |
| GND | Common system ground |
| SCL | STM32 PB8 |
| SDA | STM32 PB9 |
| INT | STM32 PB4 |
| RST | STM32 PB5 |

## Safety Notes

- PCA9685 OE is active-low.
- A high level on OE disables all PWM outputs.
- BNO085 INT is active-low.
- BNO085 RST is active-low.
- Servo power must come from a suitable external regulated supply.
- Servo power must not be sourced from the NUCLEO 3.3 V rail.
- The STM32, PCA9685, BNO085, and external servo supply must share a common ground.
