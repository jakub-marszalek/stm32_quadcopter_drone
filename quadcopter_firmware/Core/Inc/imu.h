/**
  * @file   imu.h
  * @brief  This file contains all the function prototypes for the imu.c file.
  *
  * Copyright (c) 2026 Jakub Marszałek
  *
  * SPDX-License-Identifier: MIT
  *
  * This software is provided "as is", without warranty of any kind.
  * See the LICENSE file for details.
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef IMU_H
#define IMU_H

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "imu_regs.h"
#include "imu_calib.h"

/* Defines -------------------------------------------------------------------*/
#define IMU_CFG_GYRO_SENS  (IMU_FS_G_2000_DPS_SENS)
#define IMU_CFG_ACCEL_SENS (IMU_FS_XL_16_G_SENS)

/* Exported typedef ----------------------------------------------------------*/
/**
  * @brief  IMU error states.
  */
typedef enum {
    IMU_OK = 0,
    IMU_ERR_SPI,
    IMU_ERR_WHO_AM_I,
    IMU_ERR_CHECK,
    IMU_ERR_TIMEOUT,
    IMU_ERR_DMA_STATE
} imu_status_t;

/**
  * @brief  IMU raw data structure.
  */
typedef struct {
    int16_t gyro[3];        /* in x, y, z order                             */
    int16_t accel[3];       /* in x, y, z order                             */
    uint32_t timestamp;     /* DWT->CYCCNT when data-ready interrupt occurs */
    uint32_t seq_number;    /* data-ready interrupt number                  */
} imu_raw_data_t;

/**
  * @brief  IMU physical values data structure.
  */
typedef struct {
    float gyro_dps[3];      /* [°/s] in X, Y, Z order */
    float accel_g[3];       /* [ g ] in X, Y, Z order */
    float dt;               /* [ s ]                  */
    bool dt_valid;
    uint32_t seq_number;
} imu_data_t;

/**
  * @brief  SPI data transfer logs.
  */
typedef struct {
    uint32_t drdy_count;        /* data-ready interrupts counter                                      */
    uint32_t overrun_count;     /* data-ready interrupt when transfer is already running (BUSY state) */
    uint32_t dma_cplt_count;    /* DMA transfer complete interrupts counter                           */
    uint32_t dma_error_count;   /* data transfer failed (return status != HAL_OK)                     */
    uint32_t dma_last_error;    /* last error code captured in the SPI error interrupt                */
} imu_logs_t;

/* Exported function prototypes ----------------------------------------------*/
/**
  * @brief   Initializes the LSM6DSV16X IMU sensor with given configuration - see README.md file.
  *
  * @retval  IMU_OK            Success.
  * @retval  IMU_ERR_SPI       SPI transfer failure.
  * @retval  IMU_ERR_WHO_AM_I  WHO_AM_I register value is different than expected.
  * @retval  IMU_ERR_CHECK     Value written to register is different than expected.
  * @retval  IMU_ERR_TIMEOUT   SW_RESET bit did not self-clear within timeout interval.
  *
  * @note    This function must be called before any other IMU function.
  */
imu_status_t imu_init(void);

/**
  * @brief   Starts data-ready interrupts on INT2 sensor pin by configuring ODR and operating mode for both
  *          accelerometer and gyroscope.
  *
  * @retval  IMU_OK             Success.
  * @retval  IMU_ERR_SPI        SPI transfer failure.
  * @retval  IMU_ERR_DMA_STATE  IMU is already started (imu_dma_state != IMU_DMA_STOPPED).
  * @retval  IMU_ERR_CHECK      Value written to register is different than expected.
  *
  * @note    This function must be called after imu_init().
  */
imu_status_t imu_start(void);

/**
  * @brief  Triggers sensor data transfer over DMA when data-ready interrupt is detected.
  *
  * @note   If starting the DMA transfer fails, CS is set back to high and the state returns to
  *         IMU_DMA_WAITING so the next interrupt can retry.
  */
void imu_drdy_irq(void);

/**
  * @brief  Completes the DMA data transfer setting CS to high and returning the state to IMU_DMA_WAITING.
  *
  * @note   Called from the HAL_SPI_TxRxCpltCallback() when the SPI1 transfer finishes.
  */
void imu_dma_cplt_irq(void);

/**
  * @brief  Handles the SPI error interrupt.
  * @param  error_code  The SPI instance error code
  */
void imu_dma_error_irq(uint32_t error_code);

/**
  * @brief   Gets the new raw data sample from one of the SPI buffers.
  *
  * @param   raw_data  Pointer to the IMU raw data structure
  *
  * @retval  true   New data sample has been read
  * @retval  false  There was no new data sample
  */
bool imu_get_raw_data(imu_raw_data_t *raw_data);

/**
  * @brief   Converts raw data from sensor into physical values.
  *
  * @param   raw_data  Pointer to the IMU raw data structure
  * @param   data      Pointer to the output data structure
  * @param   calib     Pointer to the IMU calibration values structure
  *
  * @retval  true   Data has been converted and stored in data structure
  * @retval  false  Pointer passed to function is NULL
  */
bool imu_get_data(const imu_raw_data_t *raw_data, imu_data_t *data, const imu_calib_t *calib);

/**
  * @brief  Copies current SPI DMA transfer statistics to given structure.
  *
  * @param  logs  Address of the logs structure
  *
  * @note   If the NULL is passed, the call is ignored.
  */
void imu_get_logs(imu_logs_t *logs);

#endif //IMU_H
