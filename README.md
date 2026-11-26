# STM32 Quadcopter drone

This project is a custom quadcopter drone powered by a flight controller based on **STM32F411CEU6** MCU. The main goals
of this project are to design a custom flight controller PCB, develop firmware with a PID control loop, and assemble the 
complete device.

### Current stage of the project: In Progress (v0.1) ⚙
At this stage, the key areas of focus are:
- Integrate the IMU sensor with the MCU
- Stream sensor measurements over SPI using DMA triggered by data-ready interrupts
- Implement ping-pong buffers to prevent race conditions

Currently, the hardware is in the prototyping stage. Circuit covers an MCU and IMU sensor.
<p align="center">
    <img src="docs/hardware/board_side.jpeg" alt="flight controller prototype v0.1" width="500" height="580"/>
</p>

## Hardware
* **MCU:** STM32F411CEU6 (WeAct BlackPill, ARM Cortex M4, 100 MHz)
* **IMU:** STMicroelectronics LSM6DSV16X (SparkFun breakout board)
* **Prototyping:** Perfboard prototype (v0.1)

### Pinout & wiring
| Signal    | MCU     | IMU          | Note |
| ------    | ---     | ---          | ---- |
| SPI1_MOSI | ``PA7 ``| ``SDA/PICO`` | SPI1 data to sensor |
| SPI1_MISO | ``PA6`` | ``POCI``     | SPI1 data from sensor |
| SPI1_SCK  | ``PA5`` | ``SCL/SCLK`` | SPI1 clock |
| IMU_CS    | ``PA4`` | ``CS``       | Chip select (GPIO output) |
| IMU_EXTI  | ``PB0`` | ``INT2``     | Data-ready interrupt (``EXTI0``)|

Wiring details are shown in the [schematics](docs/hardware/schematics.pdf) and on the
[bottom view](docs/hardware/board_bottom.jpeg) of the board.

### Passive components
* **Series resistors** (47 Ω): Placed on signal lines to prevent SPI signal ringing
* **Decoupling capacitor** (ceramic 100nF): Placed close to IMU power pins for high-frequency noise filtering
* **Bulk capacitor** (electrolytic 100uF): Placed on the main power rail to stabilize voltage

