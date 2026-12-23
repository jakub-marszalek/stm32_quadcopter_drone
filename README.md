# STM32 Quadcopter drone

A custom quadcopter powered by a flight controller based on **STM32F411CEU6** MCU. The main goals of this project are to 
design a custom flight controller PCB, develop firmware with a PID control loop, and assemble the complete device.

---

> [!WARNING]
> **Safety & Legal Disclaimer**
>
> This project is an experimental UAV/quadcopter prototype developed strictly for educational and portfolio purposes. 
> It has not undergone formal safety certification, regulatory approval, or compliance testing.
>
> High-speed propellers, LiPo batteries, high-current electronics, and experimental flight control firmware carry 
> inherent risks of severe personal injury, fire, or property damage. Any replication, modification, assembly, or 
> operation of the hardware or software provided in this repository is undertaken entirely at your own risk.
>
> The author provides all materials **"as is"** without any warranties and assumes **no responsibility or liability** 
> for any injuries, damages, losses, or legal consequences resulting from the use or misuse of this project.

---

### Current stage of development

**In Progress (v0.2) 🛠️**

Done in the previous stage (v0.1):
- [x] Integrate the IMU sensor with the MCU
- [x] IMU data transmission over SPI using DMA triggered by data-ready interrupts
- [x] Ping-pong buffering that prevents race conditions
- [x] Conversion to physical units, NED axes mapping, initial IMU calibration 
- [x] Attitude estimation with Mahony filter
- [x] UART telemetry and data visualization

Next at current stage (v0.2):
- [ ] Integrate the radio receiver with the MCU
- [ ] Establish connection between radio receiver and transmitter
- [ ] Parse and verify CRSF frames
- [ ] Read RC channel inputs from the transmitter

Currently, the hardware is in the prototyping stage and the Mahony filter is already working.

<div align="center">
    <table>
        <tr>
            <td align="center" valign="top">
                <img src="docs/hardware/board_side.jpeg" alt="flight controller prototype v0.1 - side" width="260"/>
            </td>
            <td align="center" valign="top">
                <img src="docs/hardware/board_top.jpeg" alt="flight controller prototype v0.1 - top" width="260"/>
            </td>
            <td align="center" valign="top">
                <img src="docs/hardware/board_bottom.jpeg" alt="flight controller prototype v0.1 - bottom" width="260"/>
            </td>
        </tr>
        <tr>
            <td colspan="3" align="center" valign="top">
                <img src="docs/tools/pfd.gif" alt="Primary Flight Display gif" width="650"/>
            </td>
        </tr>
    </table>
</div>

## List of contents
- [Overview](#stm32-quadcopter-drone)
- [Current stage of development](#current-stage-of-development)
- [Hardware and assembly](#hardware-and-assembly)
  - [Components](#components) 
  - [Pinout and wiring](#pinout-and-wiring)
- [Firmware](#firmware)
  - [SPI configuration](#spi-configuration)
  - [IMU configuration](#imu-configuration-lsm6dsv16x)
    - [IMU to MCU communication](#imu-to-mcu-communication)
    - [Ping-pong buffering](#ping-pong-buffering)
    - [IMU calibration](#imu-calibration)
    - [Axes convention](#axes-convention)
    - [Timing and diagnostics](#timing-and-diagnostics)
  - [Mahony filter](#mahony-filter)
  - [Data logging and additional tools](#data-logging-and-additional-tools)
- [License](#license)

## Hardware and assembly

This section covers the current hardware prototype, including components, pinout, and wiring.

### Components

Electronics:

| Component     | Part                                                    | Qty |
|---------------|---------------------------------------------------------|-----|
| MCU           | STM32F411CEU6 (WeAct BlackPill, ARM Cortex M4, 96 MHz)  | 1   |
| IMU           | STMicroelectronics LSM6DSV16X (SparkFun breakout board) | 1   |
| Circuit board | Perfboard prototype (v0.1)                              | 1   |

Passive components:

| Component            | Value                 | Placement        | Role                            | Qty |
|----------------------|-----------------------|------------------|---------------------------------|-----|
| Series resistors     | 47 Ω                  | SPI lines        | Prevent singal ringing          | 4   |
| Decoupling capacitor | 100 nF (ceramic)      | IMU power pins   | Filter the high-frequency noise | 1   |
| Bulk capacitor       | 100 µF (electrolytic) | 3.3 V power rail | Stabilize voltage               | 1   |

---

### Pinout and wiring

| Line      | MCU    | IMU        | Signal                         |
|-----------|--------|------------|--------------------------------|
| SPI1_MOSI | `PA7 ` | `SDA/PICO` | SPI1 data to sensor            |
| SPI1_MISO | `PA6`  | `POCI`     | SPI1 data from sensor          |
| SPI1_SCK  | `PA5`  | `SCL/SCLK` | SPI1 clock                     |
| IMU_CS    | `PA4`  | `CS`       | Chip select (GPIO output)      |
| IMU_EXTI  | `PB0`  | `INT2`     | Data-ready interrupt (`EXTI0`) |

Wiring details are shown in the [schematics](docs/hardware/schematics.pdf) and on the [bottom view](docs/hardware/board_bottom.jpeg) of the board.
The block diagram below shows the signal connections:

```
+------------------+                      +-------------------+
|                  |  MOSI  PA7  ------>  | SDA / PICO        |
|    STM32F411     |  SCK   PA5  ------>  | SCL / SCLK        |
|    (BlackPill)   |  MISO  PA6  <------  | POCI              |
|                  |  CS    PA4  ------>  | CS                |
|                  |  EXTI0 PB0  <------  | INT2 (data ready) |
+------------------+                      |    LSM6DSV16X     |
                                          +-------------------+
```

## Firmware

The firmware is written in C, and it is based on the STM32 HAL with peripheral initialization generated in STM32CubeMX.
FreeRTOS and a task-based structure is planned for later stages.

### SPI configuration

At this stage of the project, the only device connected over SPI is the [IMU](#imu-configuration-lsm6dsv16x). Additional 
sensors are expected to use I2C in the future.

| Parameter     | Value                                                              |
|---------------|--------------------------------------------------------------------|
| Peripheral    | SPI1, full-duplex master                                           |
| Clock         | 3 MHz (96 MHz / prescaler 32)                                      |
| Data frame    | 8 bit, MSB first                                                   |
| Mode          | CPOL/CPHA: mode 0                                                  |
| Chip select   | Software, GPIO `PA4` (active low)                                  |
| Data transfer | DMA TX + RX, started by data-ready interrupt, completion interrupt |

A burst read from IMU contains 13 bytes: 
- 1 address byte (`OUTX_L_G`) 
- 12 data bytes.

**Note:** At 3 MHz it takes about 35 µs. Currently, the ODR of the sensor is 1920 Hz, so sampling period is about 520 µs.
Data transfer occupies about 7% of sampling period. ODR may change in future stages since the digital filters are 
not configured yet.

---

### IMU configuration (LSM6DSV16X)

| Parameter                | Gyroscope             | Accelerometer          |
| ---                      | ---                   | ---                    |
| Output data rate (ODR)   | 1920 Hz               | 1920 Hz                |
| Full scale               | ±2000 dps             | ±16 g                  |
| Sensitivity              | 70 mdps/LSB           | 0.488 mg/LSB           |
| Operating mode           | High-performance      | High-performance       |

**Note:** The output data rate may still change since the digital filters are not configured yet.

Common settings:
- Software reset on init, `WHO_AM_I` register check
- `I2C` and `I3C` interfaces disabled
- Block data update (BDU) enabled; LSB and MSB are always read together
- Register address auto-increment enabled to read all data in one burst
- Gyroscope data-ready interrupt signal assigned to the `INT2` sensor pin
- Data-ready interrupt in pulsed mode, masked until the digital filters settle

Every configuration register is read back and verified after writing. The sensor starts producing data after the 
`imu_start()`, which is called after an initialization - `imu_init()`.

---

#### IMU to MCU communication

Each new data sample triggers one DMA transfer. The CPU always picks up the latest data without waiting for samples.
Communication between the IMU and the MCU is shown on the diagram below:

```
 LSM6DSV16X                        STM32F411
 ----------                        ---------
 new sample ready
      |
      | INT2 pulse (data-ready)
      v
 PB0 / EXTI0 ---------------->  imu_drdy_irq()
                                   | read timestamp (DWT->CYCCNT), increase the sequence number
                                   | take a FREE buffer, CS low
                                   v
                                SPI1 TX/RX DMA (13 bytes)
                                   |
                                   v
                                DMA complete IRQ
                                imu_dma_cplt_irq()
                                   | CS high
                                   | buffer -> READY
                                   v
                                main loop
                                imu_get_raw_data()   raw int16 + sequence number + timestamp
                                   |
                                   v
                                imu_get_data()       gyro [dps], accel [g], dt [s]
```

---

#### Ping-pong buffering

To prevent corrupted data samples caused by writing to and reading from the RX buffer at the same time, ping-pong
buffering is used.

The target buffer is selected when the data-ready interrupt triggers its handler. A buffer starts in `FREE` state which 
allows DMA to take it, then the buffer changes state to `DMA` since the data transfer is running. When the data transfer 
is complete, the state is changed to `READY`.

The main loop reads only from a buffer that is in `READY` state, so DMA and the application never touch the same memory 
simultaneously. Once the data is read by application, the buffer returns to the `FREE` state.

At most one buffer is in `READY` state. A newer data sample replaces the older one that was not read, so the application
always goes with the latest data. 

**Note:** Reading a buffer is done with interrupts briefly disabled (copy of 13 bytes, about 1 µs).

The buffer state diagram is shown below:

```
            Data-ready              DMA complete                get_raw_data
   FREE -----------------> DMA ---------------------> READY --------------------> FREE
     ^                      |                           |
     |      DMA/SPI error   |                           | replaced by a newer
     +----------------------+                           | sample (old one freed)
     |                                                  |
     +--------------------------------------------------+
```

---

#### IMU calibration

The calibration is performed once, at startup, while the device stands still (work in progress, the full calibration is
planned for later stages). The current procedure is shown below:

1. **Gyroscope bias** - the mean value of each gyroscope axis is calculated and later subtracted from the measurements.
2. **Motion detection** - checks gyro and accel standard deviation to reject calibration if the drone was moved.
3. **Gravity vector check** - verifies that the acceleration vector magnitude at rest is close to `1g`.

Data sample gaps and total calibration time are monitored. If any check fails, the calibration is not applied and the drone
**CANNOT BE ARMED**. Calibration status codes are documented in [`imu_calib.h`](quadcopter_firmware/Core/Inc/imu_calib.h).

---

#### Axes convention

The sensor axes are mapped in software to the NED (North-East-Down) convention. The mapping is applied in `imu_get_data()`, 
when the raw data is converted to physical units.

| NED axis    | Sensor axis |
|-------------|-------------|
| X (forward) |  X          |
| Y (right)   | -Y          |
| Z (down)    | -Z          |

**Note:** The mapping depends on how the sensor board is mounted on the drone. To match this convention, the X axis arrow
on the breakout PCB should point forward. See the [top of the prototype board](docs/hardware/board_top.jpeg).

---

#### Timing and diagnostics

Each data sample includes:
  - Sequence number
  - `DWT->CYCCNT` timestamp marking measurement time
  - Validated time delta `dt`

The driver also reports counters for data-ready events, overruns, DMA completions, SPI/DMA errors, and the last HAL 
status via `imu_get_logs()` (inspectable live in the debugger).

## Mahony filter

A Mahony filter algorithm has been implemented in the quadcopter firmware to estimate its attitude by fusing gyro and 
accelerometer data with quaternions in the NED convention.

**Reason behind choosing Mahony filter:**
It was chosen for sensor fusion due to its use of quaternions which prevent gimbal lock phenomenon. A Mahony filter has
relatively low CPU overhead and the more complex filter like Kalman's was not needed to stabilize the drone.

The filter uses data in physical units from `imu_get_data()` and a validated time delta (`dt`) to update the attitude 
quaternion which is kept in the `mahony.c` across the runtime. Time delta must be valid, otherwise the quaternion update 
is skipped.

Roll and pitch Euler angles are computed on the MCU for telemetry and visualization. Yaw is intentionally omitted as
there is no magnetometer yet. Current filter gains (`MAHONY_KP` and `MAHONY_KI`) are temporary because motor vibrations 
are not present at this stage. Full filter tuning is planned for the later stages of the project. See the Mahony tuning
tool in [tools/README.md](tools/README.md).

**Mahony filter block diagram:**
```
   +---------------+            +-------------+                 +-------------+
   | Accelerometer |  a         |    Error    |                 |  Predicted  |
   |               | ---------> | Calculation | <---------------|  Direction  |
   +---------------+            +-------------+                 +-------------+
                                       | e                             ^
                                       v                               |
                                +-------------+                        |
                                |     PI      | with anti-windup       |
                                | Controller  |                        |
                                +-------------+                        |
                                       |                               |
                                       | correction                    |
                                       v                               |
   +---------------+   w             +---+                             |
   |   Gyroscope   | --------------->| + |                             |
   +---------------+                 +---+                             |
                                       | w_corrected                   |
                                       v                               |
                                +-------------+                        |            +----------------+
                                | Quaternion  |               q        |            |     Final      |
                                | Integration | -----------------------+----------->| Orientation q  |    
                                +-------------+                                     +----------------+                                                              
```

Source that helped me to understand the topic: 
[Mahony Filter - itohi](https://itohi.com/snippets/filters/sensor-fusion-mahony/)

## Data logging and additional tools

USB CDC logging functions are already integrated into the firmware and controlled by the `LOG_USB_MODE` constant in 
[`log_usb.h`](quadcopter_firmware/Core/Inc/log_usb.h). These functions provide the ability to visualize data in real-time,
and save it to a CSV file.

For modes description and usage instructions, see the [`tools/README.md`](tools/README.md) file.

## License

- **Firmware (`quadcopter_firmware/`):** Licensed under the [MIT License](LICENSE).
- **Hardware & Schematics (`docs/`):** Licensed under the [CERN-OHL-P v2](docs/LICENSE).