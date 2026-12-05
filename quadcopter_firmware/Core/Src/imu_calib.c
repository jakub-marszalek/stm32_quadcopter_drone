/**
  * @file   imu_calib.c
  * @brief  This file contains the LSM6DSV16X IMU sensor calibration functions.
  *
  * Copyright (c) 2026 Jakub Marszałek
  *
  * SPDX-License-Identifier: MIT
  *
  * This software is provided "as is", without warranty of any kind.
  * See the LICENSE file for details.
  */

/* Includes ------------------------------------------------------------------*/
#include "imu_calib.h"
#include "imu.h"
#include "main.h"
#include <math.h>

/* Defines -------------------------------------------------------------------*/
#define STARTUP_SAMPLES               (5000u)
#define STARTUP_MAX_MISSED_SAMPLES    (25u)    /* less than 1% of the all samples */
#define STARTUP_TIMEOUT_MS            (6500u)

/* Gyro calibration */
#define STARTUP_GYRO_MAX_STDDEV       (3.5f)
#define STARTUP_GYRO_MAX_ABS_BIAS_DPS (2.0f)   /* 2 * ±1 dps from datasheet       */

/* Accelerometer calibration */
#define STARTUP_ACCEL_VEC_TOL_G       (0.12f)
#define STARTUP_ACCEL_VEC_MAX_G       (1.0f + (STARTUP_ACCEL_VEC_TOL_G))
#define STARTUP_ACCEL_VEC_MIN_G       (1.0f - (STARTUP_ACCEL_VEC_TOL_G))
#define STARTUP_ACCEL_MAX_STDDEV      (80.0f)

/* Private functions ---------------------------------------------------------*/
/**
  * @brief   Converts angular rate from degrees per second to raw LSB.
  *
  * @param   gyro_dps  Angular rate in degrees per second
  * @return  float  Raw sensor value in LSB
  */
static float imu_gyro_dps_to_lsb(const float gyro_dps)
{
    return gyro_dps * 1000.0f / IMU_CFG_GYRO_SENS;
}

/**
  * @brief   Converts acceleration value from g to raw LSB.
  *
  * @param   accel_g  Acceleration in g
  * @return  float  Raw sensor value in LSB
  */
static float imu_accel_g_to_lsb(const float accel_g)
{
    return accel_g * 1000.0f / IMU_CFG_ACCEL_SENS;
}

/**
  * @brief   Updates the mean value in Welford's online algorithm.
  *
  * @param   old_mean   Current mean value before the update
  * @param   x          New data sample
  * @param   n          Sample count (starting from 1 and including x)
  * @param   delta_out  Result of (x - old_mean) subtraction used when updating M2; may be NULL
  *
  * @return  float  Updated mean value
 */
static float welford_update_mean(const float old_mean, const float x, const float n, float *delta_out)
{
    const float delta = x - old_mean;
    if (NULL != delta_out) {
        *delta_out = delta;
    }
    return old_mean + delta / n;
}

/**
  * @brief   Updates the M2 value in Welford's online algorithm.
  *
  * @param   old_m2       Current M2 value before the update
  * @param   curr_mean    Updated mean value after calling welford_update_mean()
  * @param   x            New data sample (same sample that was used to update the mean)
  * @param   delta_first  Result of (x - old_mean) subtraction from the mean update function
  *
  * @return  float  Updated M2 value
  *
  * @note    Must be called after the welford_update_mean() for the same sample to work properly.
  */
static float welford_update_m2(const float old_m2, const float curr_mean, const float x, const float delta_first)
{
    const float delta_second = x - curr_mean;
    return old_m2 + delta_first * delta_second;
}

/* Public functions ----------------------------------------------------------*/
imu_calib_status_t imu_calibrate_startup(imu_calib_t *calib)
{
    if (NULL == calib) {
        return CALIB_ERR_NULL;
    }

    /* initialize gyro fields in the structure */
    calib->gyro_bias[0] = 0.0f;
    calib->gyro_bias[1] = 0.0f;
    calib->gyro_bias[2] = 0.0f;
    calib->gyro_calibrated = false;

    /* initialize variables for the Welford's online algorithm */
    float mean_gyro[3]    = {0.0f, 0.0f, 0.0f};
    float m2_gyro[3]      = {0.0f, 0.0f, 0.0f};
    float mean_acc_vector = 0.0f;
    float mean_accel[3]   = {0.0f, 0.0f, 0.0f};
    float m2_accel[3]     = {0.0f, 0.0f, 0.0f};

    uint32_t collected = 0u;

    /* initialize variables for sequence numbers validation */
    bool have_previous_data = false;
    uint32_t previous_seq   = 0u;
    uint32_t missed_samples = 0u;

    /* main startup calibration loop */
    const uint32_t start = HAL_GetTick();
    do {
        if (HAL_GetTick() - start >= STARTUP_TIMEOUT_MS) {
            return CALIB_ERR_TIMEOUT;
        }

        /* get new raw data sample */
        imu_raw_data_t raw_data;
        if (!imu_get_raw_data(&raw_data)) {
            continue;
        }

        /* check data sequence number to spot missed samples */
        if (!have_previous_data) {
            have_previous_data = true;
            previous_seq = raw_data.seq_number;
        } else {
            const uint32_t seq = raw_data.seq_number;

            if (seq > previous_seq) {
                const uint32_t diff = seq - previous_seq;
                if (diff > 1u) {
                    missed_samples += diff - 1u;
                }
            } else {
                missed_samples++;
            }

            previous_seq = seq;
        }

        /* reject further calibration if significant amount of data was skipped */
        if (missed_samples > STARTUP_MAX_MISSED_SAMPLES) {
            return CALIB_ERR_MISSED_DATA;
        }

        /* Welford's algorithm ---------------------*/
        collected++;
        const float n = (float)collected;

        for (uint8_t i = 0u; i < 3u; i++) {
            const float x_gyro = raw_data.gyro[i];
            float gyro_delta_first = 0.0f;

            const float x_accel = raw_data.accel[i];
            float accel_delta_first = 0.0f;

            /* update the mean and the m2 values for both accel and gyro */
            mean_gyro[i]  = welford_update_mean(mean_gyro[i], x_gyro, n, &gyro_delta_first);
            m2_gyro[i]    = welford_update_m2(m2_gyro[i], mean_gyro[i], x_gyro, gyro_delta_first);

            mean_accel[i] = welford_update_mean(mean_accel[i], x_accel, n, &accel_delta_first);
            m2_accel[i]   = welford_update_m2(m2_accel[i], mean_accel[i], x_accel, accel_delta_first);
        }

        /* accelerometer vector length */
        const float raw_acc_x = raw_data.accel[0];
        const float raw_acc_y = raw_data.accel[1];
        const float raw_acc_z = raw_data.accel[2];
        const float curr_accel_vec = sqrtf(raw_acc_x * raw_acc_x + raw_acc_y * raw_acc_y + raw_acc_z * raw_acc_z);

        mean_acc_vector = welford_update_mean(mean_acc_vector, curr_accel_vec, n, NULL);
    } while (collected < STARTUP_SAMPLES);

    /* prevent from dividing by 0 */
    if (collected <= 1u) {
        return CALIB_ERR_NO_DATA;
    }

    /* validate acceleration vector - is must be around 1g when sensor lies stable */
    const float min_vec = imu_accel_g_to_lsb(STARTUP_ACCEL_VEC_MIN_G);
    const float max_vec = imu_accel_g_to_lsb(STARTUP_ACCEL_VEC_MAX_G);

    if (mean_acc_vector < min_vec || mean_acc_vector > max_vec) {
        return CALIB_ERR_ACCEL_VECTOR;
    }

    /* check gyro and accel standard deviations and validate bias for gyro */
    for (uint8_t i = 0u; i < 3u; i++) {
        const float gyro_var    = m2_gyro[i] / ((float)collected - 1.0f);
        const float gyro_stddev = sqrtf(gyro_var);

        if (gyro_stddev > STARTUP_GYRO_MAX_STDDEV) {
            return CALIB_ERR_GYRO_STDDEV;
        }

        if (fabsf(mean_gyro[i]) > imu_gyro_dps_to_lsb(STARTUP_GYRO_MAX_ABS_BIAS_DPS)) {
            return CALIB_ERR_GYRO_ABS_BIAS;
        }

        const float accel_var    = m2_accel[i] / ((float)collected - 1.0f);
        const float accel_stddev = sqrtf(accel_var);

        if (accel_stddev > STARTUP_ACCEL_MAX_STDDEV) {
            return CALIB_ERR_ACCEL_STDDEV;
        }
    }

    /* gyro successfully calibrated */
    calib->gyro_bias[0] = mean_gyro[0];
    calib->gyro_bias[1] = mean_gyro[1];
    calib->gyro_bias[2] = mean_gyro[2];
    calib->gyro_calibrated = true;

    return CALIB_OK;
}