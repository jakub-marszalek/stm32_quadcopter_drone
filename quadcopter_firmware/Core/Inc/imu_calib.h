/**
  * @file   imu_calib.h
  * @brief  This file contains all the function prototypes for the imu_calib.c file.
  *
  * Copyright (c) 2026 Jakub Marszałek
  *
  * SPDX-License-Identifier: MIT
  *
  * This software is provided "as is", without warranty of any kind.
  * See the LICENSE file for details.
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef IMU_CALIB_H
#define IMU_CALIB_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>

/* Exported typedef ----------------------------------------------------------*/
/**
  * @brief  IMU calibration status codes.
  */
typedef enum {
    CALIB_OK = 0,               /* Calibration succeeded                                       */
    CALIB_ERR_NULL,             /* NULL pointer passed to calibration function                 */
    CALIB_ERR_TIMEOUT,          /* Calibration exceeded maximum allowed time                   */
    CALIB_ERR_MISSED_DATA,      /* Too many data samples were missed during the calibration    */
    CALIB_ERR_NO_DATA,          /* Fewer than 2 valid samples were collected                   */
    CALIB_ERR_GYRO_STDDEV,      /* Gyro standard deviation exceeded the limit (sensor moved)   */
    CALIB_ERR_GYRO_ABS_BIAS,    /* Gyro bias outside allowed range (possible sensor fault)     */
    CALIB_ERR_ACCEL_VECTOR,     /* Acceleration gravity vector magnitude outside allowed range */
    CALIB_ERR_ACCEL_STDDEV      /* Accel standard deviation exceeded the limit (sensor moved)  */
} imu_calib_status_t;

/**
  * @brief  IMU calibration data.
  */
typedef struct {
    float gyro_bias[3];     /* Gyro bias per axis (in x, y, z order) in LSB   */
    bool gyro_calibrated;   /* True if gyro calibration succeeded             */
} imu_calib_t;

/* Exported function prototypes ----------------------------------------------*/
/**
  * @brief   Performs the initial IMU calibration procedure. Includes gyro bias, acceleration gravity vector magnitude
  *          and standard deviations check for both gyro and accel measurements.
  *
  * @param   calib  Pointer to the calibration data structure
  * @return  imu_calib_status_t  IMU calibration status code (see enum description)
  */
imu_calib_status_t imu_calibrate_startup(imu_calib_t *calib);

#endif  // IMU_CALIB_H
