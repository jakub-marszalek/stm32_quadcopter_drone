# STM32 Quadcopter drone

This project is a custom quadcopter drone powered by a flight controller based on **STM32F411CEU6** MCU. The main goals
of this project are to design a custom flight controller PCB, develop firmware with a PID control loop, and assemble the 
complete device.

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

### Current stage of the project - In Progress (v0.1) 🛠️

- [x] Integrate the IMU sensor with the MCU
- [x] Stream sensor measurements over SPI using DMA triggered by data-ready interrupts
- [x] Ping-pong buffering that prevents race conditions
- [x] Data sample timestamps and `dt` calculation for PID controller in future
- [x] Conversion to physical units
- [x] Error handling for SPI/DMA failures with logs
- [x] Initial IMU sensor calibration with status codes
- [x] NED (North-East-Down) axes mapping

**Next at this stage:**
- [ ] Attitude estimation with Mahony filter
- [ ] UART telemetry for data visualization
- [ ] Digital filters

Currently, the hardware is in the prototyping stage. Circuit covers an MCU and IMU sensor.
<p align="center">
    <img src="docs/hardware/board_side.jpeg" alt="flight controller prototype v0.1" width="500" height="580"/>
</p>

---

## Hardware

* **MCU:** STM32F411CEU6 (WeAct BlackPill, ARM Cortex M4, 96 MHz)
* **IMU:** STMicroelectronics LSM6DSV16X (SparkFun breakout board)
* **Prototyping:** Perfboard prototype (v0.1)

### Pinout & wiring
| Signal    | MCU      | IMU          | Note                             |
|-----------|----------|--------------|----------------------------------|
| SPI1_MOSI | ``PA7 `` | ``SDA/PICO`` | SPI1 data to sensor              |
| SPI1_MISO | ``PA6``  | ``POCI``     | SPI1 data from sensor            |
| SPI1_SCK  | ``PA5``  | ``SCL/SCLK`` | SPI1 clock                       |
| IMU_CS    | ``PA4``  | ``CS``       | Chip select (GPIO output)        |
| IMU_EXTI  | ``PB0``  | ``INT2``     | Data-ready interrupt (``EXTI0``) |

Wiring details are shown in the [schematics](docs/hardware/schematics.pdf) and on the [bottom view](docs/hardware/board_bottom.jpeg) of the board.

### Block diagram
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

### Passive components
* **Series resistors** (47 Ω): Placed on signal lines to prevent SPI signal ringing
* **Decoupling capacitor** (ceramic 100nF): Placed close to IMU power pins for high-frequency noise filtering
* **Bulk capacitor** (electrolytic 100uF): Placed on the main power rail to stabilize voltage

---

## Firmware

The firmware is written in C, and it is based on the STM32 HAL. FreeRTOS is planned for later stages.

The IMU driver ``imu.c`` is mainly driven by interrupts and DMA, so the CPU never waits for the sensor. 
Blocking transfers are used only in the initialization functions. All the interrupt handlers operate on integer 
numbers. Floating point conversion happen only outside the interrupts with hardware FPU (enabled and verified).

### SPI configuration

| Parameter     | Value                                                              |
|---------------|--------------------------------------------------------------------|
| Peripheral    | SPI1, full-duplex master                                           |
| Clock         | 3 MHz (96 MHz / prescaler 32)                                      |
| Data frame    | 8 bit, MSB first                                                   |
| Mode          | CPOL/CPHA: mode 0                                                  |
| Chip select   | Software, GPIO `PA4` (active low)                                  |
| Data transfer | DMA TX + RX, started by data-ready interrupt, completion interrupt |

A burst read contains 13 bytes: 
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

Common settings:
- Software reset on init, `WHO_AM_I` register check
- `I2C` and `I3C` interfaces disabled
- Block data update (BDU) enabled; LSB and MSB are always read together
- Register address auto-increment enabled to read all data in one burst
- Gyroscope data-ready interrupt signal assigned to the `INT2` sensor pin
- Data-ready interrupt in pulsed mode, masked until the digital filters settle

Every configuration register is read back and verified after writing. The sensor starts producing data after the 
`imu_start()`, which is called after an initialization.

**Note:** The output data rate may still change since the digital filters are not configured yet.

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

Reading a buffer is done with interrupts briefly disabled (copy of 13 bytes, about 1 µs).

#### Axis convention

The sensor axes are mapped in software to the NED (North-East-Down) convention used by the flight control: X points 
forward, Y points right and Z points down. The mapping is applied in `imu_get_data()`, when the raw data is converted 
to physical units. Raw data returned by `imu_get_raw_data()` and the calibration procedure use the sensor's own axes.

| NED axis    | Sensor axis |
|-------------|-------------|
| X (forward) | X           |
| Y (right)   | -Y          |
| Z (down)    | -Z          |

**Note:** The mapping depends on how the sensor board is mounted on the drone. It has to be updated if the
board orientation changes.

#### Sample metadata and timing

- **Sequence number**: value of the data-ready counter at the moment the transfer started. A gap in numbering means
  that samples were skipped.
- **Timestamp**: `DWT->CYCCNT` captured at entry to the data-ready interrupt. Describes the moment of the
  measurement, not the end of the SPI DMA transfer.
- **dt**: `(timestamp - previous_timestamp) / SystemCoreClock`. Unsigned subtraction stays correct when the 32-bit
  counter wraps. Samples with `dt` outside the allowed range are flagged as invalid.

#### Sensor calibration procedure

The calibration is performed once, at startup, while the device stands still. It is a work in progress: the full
accelerometer calibration needs the finished frame, so it is not implemented yet. The current procedure has three parts:

1. **Gyroscope bias** - the mean value of each gyroscope axis is calculated and later subtracted from the
     measurements. If bias exceeds the limit, sensor might be faulty.

2. **Motion detection** - the standard deviation of every gyroscope and accelerometer axis is calculated. If it
   exceeds the limit, the drone was moved during the calibration and the result is rejected.

3. **Gravity vector check** - the magnitude of the measured acceleration vector at rest should be close to 1 g.
   A value outside the allowed range indicates a faulty sensor or a wrong configuration.

Samples are collected from the data-ready driven stream described above, so missed samples (gaps in the sequence
number) and a total calibration time are also monitored. If any check fails, the calibration is not applied and
the function returns an error code.

**Note**: If the calibration fails, the quadcopter cannot be armed.

##### Calibration status codes

| Code                       | Meaning                                                           |
|----------------------------|-------------------------------------------------------------------|
| `CALIB_OK`                 | Calibration succeeded                                             |
| `CALIB_ERR_NULL`           | NULL pointer passed to the calibration function                   |
| `CALIB_ERR_TIMEOUT`        | Calibration exceeded the maximum allowed time                     |
| `CALIB_ERR_MISSED_DATA`    | Too many samples were missed during the calibration               |
| `CALIB_ERR_NO_DATA`        | Fewer than 2 valid samples were collected                         |
| `CALIB_ERR_GYRO_STDDEV`    | Gyro standard deviation above the limit (sensor was moved)        |
| `CALIB_ERR_GYRO_ABS_BIAS`  | Gyro bias outside the allowed range (possible sensor fault)       |
| `CALIB_ERR_ACCEL_VECTOR`   | Gravity vector magnitude outside the allowed range                |
| `CALIB_ERR_ACCEL_STDDEV`   | Accel standard deviation above the limit (sensor was moved)       |

#### Diagnostics

The driver counts data-ready events, overruns, DMA completions and DMA/SPI errors (`imu_get_logs()`). It also stores
the last HAL error code. Counters can be watched live in the debugger.

---

## License

- **Firmware (`quadcopter_firmware/`):** Licensed under the [MIT License](LICENSE).
- **Hardware & Schematics (`docs/`):** Licensed under the [CERN-OHL-P v2](docs/LICENSE).