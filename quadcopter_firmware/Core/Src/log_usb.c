/**
  * @file   log_usb.c
  * @brief  This file contains the USB data logging driver.
  *
  * Copyright (c) 2026 Jakub Marszałek
  *
  * SPDX-License-Identifier: MIT
  *
  * This software is provided "as is", without warranty of any kind.
  * See the LICENSE file for details.
  */

/* Includes ------------------------------------------------------------------*/
#include "log_usb.h"

#if (LOG_USB_MODE != LOG_MODE_DISABLED)

#include "usbd_cdc_if.h"
#include <stdio.h>

/* Defines -------------------------------------------------------------------*/
#define USB_LOG_QUEUE_SIZE (64u)

/* Private variables ---------------------------------------------------------*/
#if (LOG_USB_MODE == LOG_USB_MODE_MAHONY)
static usb_mahony_log_t usb_queue[USB_LOG_QUEUE_SIZE];
#endif

#if (LOG_USB_MODE == LOG_USB_MODE_PFD)
static usb_pfd_log_t usb_queue[USB_LOG_QUEUE_SIZE];
#endif

static volatile uint32_t head    = 0u;
static volatile uint32_t tail    = 0u;
static volatile uint32_t dropped = 0u;

/* Public functions ----------------------------------------------------------*/
#if (LOG_USB_MODE == LOG_USB_MODE_MAHONY)
void usb_mahony_log_push(const usb_mahony_log_t *log)
{
    if (NULL == log) {
        return;
    }

    const uint32_t next = (head + 1u) & (USB_LOG_QUEUE_SIZE - 1u);
    if (next == tail) {
        dropped++;
        return;
    }

    usb_queue[head] = *log;
    head = next;
}

void usb_mahony_log_flush(void)
{
    static char buf[128];
    if (tail == head) {
        return;
    }

    const usb_mahony_log_t *log = &usb_queue[tail];
    const int n = snprintf(
        buf,
        sizeof(buf),
        "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f\r\n",
        (double)log->dt, (double)log->gyro_dps[0], (double)log->gyro_dps[1], (double)log->gyro_dps[2],
        (double)log->accel_g[0], (double)log->accel_g[1], (double)log->accel_g[2],
        (double)log->roll, (double)log->pitch
    );

    if (n <= 0 || n >= (int)sizeof(buf)) {
        tail = (tail + 1u) & (USB_LOG_QUEUE_SIZE - 1u);
        return;
    }

    if (CDC_Transmit_FS((uint8_t *)buf, (uint16_t)n) == USBD_OK) {
        tail = (tail + 1u) & (USB_LOG_QUEUE_SIZE - 1u);
    }
}
#endif

#if (LOG_USB_MODE == LOG_USB_MODE_PFD)
void usb_pfd_log_push(const usb_pfd_log_t *log)
{
    if (NULL == log) {
        return;
    }

    const uint32_t next = (head + 1u) & (USB_LOG_QUEUE_SIZE - 1u);
    if (next == tail) {
        dropped++;
        return;
    }

    usb_queue[head] = *log;
    head = next;
}

void usb_pfd_log_flush(void)
{
    static char buf[32];
    if (tail == head) {
        return;
    }

    const usb_pfd_log_t *log = &usb_queue[tail];
    const int n = snprintf(
        buf,
        sizeof(buf),
        "%.5f,%.5f\r\n",
        (double)log->roll, (double)log->pitch
    );

    if (n <= 0 || n >= (int)sizeof(buf)) {
        tail = (tail + 1u) & (USB_LOG_QUEUE_SIZE - 1u);
        return;
    }

    if (CDC_Transmit_FS((uint8_t *)buf, (uint16_t)n) == USBD_OK) {
        tail = (tail + 1u) & (USB_LOG_QUEUE_SIZE - 1u);
    }
}
#endif

#endif