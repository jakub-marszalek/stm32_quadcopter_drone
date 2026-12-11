/**
  * @file   mahony.h
  * @brief  This file contains all the function prototypes for the mahony.c file.
  *
  * Copyright (c) 2026 Jakub Marszałek
  *
  * SPDX-License-Identifier: MIT
  *
  * This software is provided "as is", without warranty of any kind.
  * See the LICENSE file for details.
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef MAHONY_H
#define MAHONY_H

/* Includes ------------------------------------------------------------------*/
#include "imu.h"

/* Exported typedef ----------------------------------------------------------*/
/**
  * @brief  Mahony filter status codes.
  */
typedef enum {
    MAHONY_OK = 0,          /* Success                                 */
    MAHONY_ERR_NULL,        /* NULL pointer passed to the function     */
    MAHONY_ERR_INV_DT,      /* Invalid delta time                      */
    MAHONY_ERR_MAX_DT,      /* Time delta exceeded the limit           */
    MAHONY_ERR_Q_NORM       /* Quaternion norm is lower than tolerance */
} mahony_status_t;

/**
  * @brief  Mahony filter data.
  */
typedef struct {
    float q[4];         /* Quaternion [w, x, y, z]              */
    float kp;           /* Filters proportional part gain       */
    float ki;           /* Filters integral part gain           */
    float integral[3];  /* Gyro bias estimate [x, y, z] [rad/s] */
} mahony_t;

/* Exported function prototypes ----------------------------------------------*/
/**
  * @brief   Initializes the Mahony filter structure.
  *
  * @param   mahony  Pointer to the Mahony filter structure
  *
  * @retval  MAHONY_OK        Success.
  * @retval  MAHONY_ERR_NULL  NULL pointer passed to the function.
  */
mahony_status_t mahony_init(mahony_t *mahony);

/**
  * @brief   Updates the actual attitude quaternion using Mahony filter algorithm.
  *
  * @param   mahony    Pointer to the Mahony filer structure
  * @param   imu_data  Pointer to the IMU data structure.
  *
  * @return  mahony_status_t  Mahony filter status code (see enum description)
  */
mahony_status_t mahony_update(mahony_t *mahony, const imu_data_t *imu_data);

/**
  * @brief   Calculates the roll and pitch Euler angles from the current quaternion.
  *
  * @param   mahony     Pointer to the Mahony filer structure.
  * @param   roll_deg   Pointer to the roll angle variable.
  * @param   pitch_deg  Pointer to the pitch angle variable.
  *
  * @retval  MAHONY_OK        Success.
  * @retval  MAHONY_ERR_NULL  NULL pointer passed to the function.
  *
  * @note    Output angles are written in degrees.
  */
mahony_status_t mahony_get_roll_pitch(const mahony_t *mahony, float *roll_deg, float *pitch_deg);

#endif //MAHONY_H
