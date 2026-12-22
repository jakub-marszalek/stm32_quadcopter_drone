/**
  * @file   log_usb.h
  * @brief  This file contains all the function prototypes for the log_usb.c file.
  *
  * Copyright (c) 2026 Jakub Marszałek
  *
  * SPDX-License-Identifier: MIT
  *
  * This software is provided "as is", without warranty of any kind.
  * See the LICENSE file for details.
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef LOG_USB_H
#define LOG_USB_H

/* Defines -------------------------------------------------------------------*/
#define LOG_USB_MODE_DISABLED (0u)  /* Disabled (default for the final build)              */
#define LOG_USB_MODE_MAHONY   (1u)  /* IMU data with Euler angles for Mahony filter tuning */
#define LOG_USB_MODE_PFD      (2u)  /* Euler angles telemetry for attitude visualization   */

#ifndef LOG_USB_MODE
#define LOG_USB_MODE          LOG_USB_MODE_DISABLED  /* Currently active mode */
#endif

#define LOG_USB_UNUSED __attribute__((unused))

/* Exported typedef ----------------------------------------------------------*/
/**
  * @brief  Mahony filter logged inputs and reference outputs for offline tuning.
  */
typedef struct {
    float dt;             /* [s]   - time delta between samples                 */
    float gyro_dps[3];    /* [dps] - gyro measurements                          */
    float accel_g[3];     /* [g]   - accelerometer measurements                 */
    float roll, pitch;    /* [°]   - MCU filter output (verification reference) */
} usb_mahony_log_t;

/**
  * @brief  Estimated attitude Euler angles in degrees.
  */
typedef struct {
    float roll;
    float pitch;
} usb_pfd_log_t;

/* Exported function prototypes ----------------------------------------------*/
#if (LOG_USB_MODE == LOG_USB_MODE_MAHONY)
/**
  * @brief  Pushes the USB Mahony filter log structure into the queue.
  * @param  log  Pointer to the log structure.
  */
void usb_mahony_log_push(const usb_mahony_log_t *log);

/**
  * @brief  Sends the queue contents to its destination.
  */
void usb_mahony_log_flush(void);
#else
static LOG_USB_UNUSED void usb_mahony_log_push(const usb_mahony_log_t *log) { (void)log; }
static LOG_USB_UNUSED void usb_mahony_log_flush(void) {}
#endif

#if (LOG_USB_MODE == LOG_USB_MODE_PFD)
/**
  * @brief  Pushes the USB PFD log structure into the queue.
  * @param  log  Pointer to the log structure.
  */
void usb_pfd_log_push(const usb_pfd_log_t *log);

/**
  * @brief  Sends the queue contents to its destination.
  */
void usb_pfd_log_flush(void);
#else
static LOG_USB_UNUSED void usb_pfd_log_push(const usb_pfd_log_t *log) { (void)log; }
static LOG_USB_UNUSED void usb_pfd_log_flush(void) {}
#endif

#endif //LOG_USB_H
