/**
  * @file   mahony.c
  * @brief  This file contains the implementation of Mahony Filter.
  *
  * Copyright (c) 2026 Jakub Marszałek
  *
  * SPDX-License-Identifier: MIT
  *
  * This software is provided "as is", without warranty of any kind.
  * See the LICENSE file for details.
  */

/* Includes ------------------------------------------------------------------*/
#include "mahony.h"
#include "main.h"
#include <math.h>

/* Defines -------------------------------------------------------------------*/
/* Parameter tuning */
#define MAHONY_KP (1.00f)
#define MAHONY_KI (0.01f)

/* Miscellaneous parameters */
#define MAHONY_MAX_DT_S       (0.1f)
#define MAHONY_NORM_VEC_TOL   (1e-6f)
#define MAHONY_INTEGRAL_LIMIT (0.02f)
#define MAHONY_PITCH_LIMIT    (1.0f)
#define DEG_TO_RAD_CONV       (0.017453292519943f)
#define RAD_TO_DEG_CONV       (57.29577951308232f)

/* Private functions ---------------------------------------------------------*/
/**
  * @brief   Clamps value to stay within the limit.
  *
  * @param   value  Value to clamp
  * @param   range  Range of the value (clamp to ± range)
  *
  * @return  float  Value within the limit
  */
static float clamp(const float value, const float range)
{
    if (value > range) return range;
    if (value < -range) return -range;
    return value;
}

/* Public functions ----------------------------------------------------------*/
mahony_status_t mahony_init(mahony_t *mahony)
{
    if (NULL == mahony) {
        return MAHONY_ERR_NULL;
    }

    /* initialize the quanternion */
    mahony->q[0] = 1.0f;
    mahony->q[1] = 0.0f;
    mahony->q[2] = 0.0f;
    mahony->q[3] = 0.0f;

    /* set filter gains */
    mahony->kp = MAHONY_KP;
    mahony->ki = MAHONY_KI;

    /* initialize the gyro bias estimate */
    mahony->integral[0] = 0.0f;
    mahony->integral[1] = 0.0f;
    mahony->integral[2] = 0.0f;

    return MAHONY_OK;
}

mahony_status_t mahony_update(mahony_t *mahony, const imu_data_t *imu_data)
{
    if (NULL == mahony || NULL == imu_data) {
        return MAHONY_ERR_NULL;
    }

    if (imu_data->dt_valid == false || imu_data->dt <= 0.0f) {
        return MAHONY_ERR_INV_DT;
    }

    const float dt = imu_data->dt;
    if (dt > MAHONY_MAX_DT_S) {
        return MAHONY_ERR_MAX_DT;
    }

    /* current quaternion to update */
    const float w = mahony->q[0];
    const float x = mahony->q[1];
    const float y = mahony->q[2];
    const float z = mahony->q[3];

    /* estimated gravity direction in the sensor system */
    const float vx = 2.0f * (x * z - y * w);
    const float vy = 2.0f * (y * z + x * w);
    const float vz = w * w - x * x - y * y + z * z;

    /* accelerometer measurements [g] */
    const float ax = -imu_data->accel_g[0];
    const float ay = -imu_data->accel_g[1];
    const float az = -imu_data->accel_g[2];

    /* initialize error variables */
    float ea_x = 0.0f, ea_y = 0.0f, ea_z = 0.0f;

    /* normalize the acceleration vector */
    const float a_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (a_norm > MAHONY_NORM_VEC_TOL) {
        const float ax_norm = ax / a_norm;
        const float ay_norm = ay / a_norm;
        const float az_norm = az / a_norm;

        /* calculate error - a x v */
        ea_x = ay_norm * vz - az_norm * vy;
        ea_y = az_norm * vx - ax_norm * vz;
        ea_z = ax_norm * vy - ay_norm * vx;
    }

    /* gyroscope measurements converted from dps to rad/s */
    const float gx = imu_data->gyro_dps[0] * DEG_TO_RAD_CONV;
    const float gy = imu_data->gyro_dps[1] * DEG_TO_RAD_CONV;
    const float gz = imu_data->gyro_dps[2] * DEG_TO_RAD_CONV;

    /* proportional part - P */
    const float wp_x = mahony->kp * ea_x;
    const float wp_y = mahony->kp * ea_y;
    const float wp_z = mahony->kp * ea_z;

    /* integral part - I */
    if (mahony->ki > 0.0f) {
        mahony->integral[0] = clamp(mahony->integral[0] + mahony->ki * ea_x * dt, MAHONY_INTEGRAL_LIMIT);
        mahony->integral[1] = clamp(mahony->integral[1] + mahony->ki * ea_y * dt, MAHONY_INTEGRAL_LIMIT);
        mahony->integral[2] = clamp(mahony->integral[2] + mahony->ki * ea_z * dt, MAHONY_INTEGRAL_LIMIT);
    }

    /* corrected angular velocity */
    const float gx_c = gx + wp_x + mahony->integral[0];
    const float gy_c = gy + wp_y + mahony->integral[1];
    const float gz_c = gz + wp_z + mahony->integral[2];

    /* derivative of the quaternion */
    const float dw = 0.5f * (-x * gx_c - y * gy_c - z * gz_c);
    const float dx = 0.5f * ( w * gx_c + y * gz_c - z * gy_c);
    const float dy = 0.5f * ( w * gy_c - x * gz_c + z * gx_c);
    const float dz = 0.5f * ( w * gz_c + x * gy_c - y * gx_c);

    /* quaternion integration and normalization */
    const float new_w = w + dw * dt;
    const float new_x = x + dx * dt;
    const float new_y = y + dy * dt;
    const float new_z = z + dz * dt;

    const float new_norm = sqrtf(new_w * new_w + new_x * new_x + new_y * new_y + new_z * new_z);
    if (new_norm > MAHONY_NORM_VEC_TOL) {
        mahony->q[0] = new_w / new_norm;    /* w */
        mahony->q[1] = new_x / new_norm;    /* x */
        mahony->q[2] = new_y / new_norm;    /* y */
        mahony->q[3] = new_z / new_norm;    /* z */
    } else {
        return MAHONY_ERR_Q_NORM;
    }

    return MAHONY_OK;
}

mahony_status_t mahony_get_roll_pitch(const mahony_t *mahony, float *roll_deg, float *pitch_deg)
{
    if (NULL == mahony || NULL == roll_deg || NULL == pitch_deg) {
        return MAHONY_ERR_NULL;
    }

    const float w = mahony->q[0];
    const float x = mahony->q[1];
    const float y = mahony->q[2];
    const float z = mahony->q[3];

    /* angles in radians */
    const float roll_rad  = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    const float pitch_rad = asinf(clamp(2.0f * (w * y - z * x), MAHONY_PITCH_LIMIT));

    /* write angles in degrees */
    *roll_deg  = roll_rad  * RAD_TO_DEG_CONV;
    *pitch_deg = pitch_rad * RAD_TO_DEG_CONV;

    return MAHONY_OK;
}
