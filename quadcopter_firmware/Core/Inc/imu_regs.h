/**
  * @file   imu_regs.h
  * @brief  This file contains the LSM6DSV16X sensor register map and bit definitions.
  *
  * Copyright (c) 2026 Jakub Marszałek
  *
  * SPDX-License-Identifier: MIT
  *
  * This software is provided "as is", without warranty of any kind.
  * See the LICENSE file for details.
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef IMU_REGS_H
#define IMU_REGS_H

/* IMU R/W masks -------------------------------------------------------------*/
#define IMU_READ_BIT     (0x80u)
#define IMU_ADDR_MASK    (0x7Fu)
#define IMU_DUMMY_BYTE   (0x00u)
#define IMU_ALL_BITS_MSK (0xFFu)

/* IMU registers -------------------------------------------------------------*/
/* IF_CFG (03h) - Note: This register is not reset during the software reset procedure. */
#define IMU_IF_CFG                 (0x03u)
#define IMU_IF_CFG_I2C_I3C_DIS_MSK (1u << 0u)
#define IMU_IF_CFG_SIM_MSK         (1u << 2u)
#define IMU_IF_CFG_PP_OD_MSK       (1u << 3u)
#define IMU_IF_CFG_H_LACTIVE_MSK   (1u << 4u)
#define IMU_IF_CFG_ASF_CTRL_MSK    (1u << 5u)
#define IMU_IF_CFG_SHUB_PU_EN_MSK  (1u << 6u)
#define IMU_IF_CFG_SDA_PU_EN_MSK   (1u << 7u)

/* INT2 CTRL (0Eh) ----------------------------*/
#define IMU_INT_2_CTRL           (0x0Eu)
#define IMU_INT_2_DRDY_XL_MSK    (1u << 0u)
#define IMU_INT_2_DRDY_G_MSK     (1u << 1u)
#define IMU_INT_2_DRDY_G_EIS_MSK (1u << 2u)
#define IMU_INT_2_FIFO_TH_MSK    (1u << 3u)
#define IMU_INT_2_FIFO_OVR_MSK   (1u << 4u)
#define IMU_INT_2_FIFO_FULL_MSK  (1u << 5u)
#define IMU_INT_2_CNT_BDR_MSK    (1u << 6u)
#define IMU_INT_2_EMB_FUNC_ENDOP (1u << 7u)

/* WHO AM I (0Fh) -----------------------------*/
#define IMU_WHO_AM_I     (0x0Fu)
#define IMU_WHO_AM_I_VAL (0x70u)

/* CTRL 1 (10h) -------------------------------*/
#define IMU_CTRL_1 (0x10u)

/* Accelerometer ODR selection */
#define IMU_CTRL_1_ODR_XL_MSK (0x0Fu)
#define IMU_ODR_XL_PWR_DOWN   (0x00u)  /* Accelerometer power-down                                 */
#define IMU_ODR_XL_1_875_HZ   (0x01u)  /* 1.875 Hz  - low-power mode                               */
#define IMU_ODR_XL_7_5_HZ     (0x02u)  /* 7.5   Hz  - high-performance and normal modes            */
#define IMU_ODR_XL_15_HZ      (0x03u)  /* 15    Hz  - low-power, high-performance and normal modes */
#define IMU_ODR_XL_30_HZ      (0x04u)  /* 30    Hz  - low-power, high-performance and normal modes */
#define IMU_ODR_XL_60_HZ      (0x05u)  /* 60    Hz  - low-power, high-performance and normal modes */
#define IMU_ODR_XL_120_HZ     (0x06u)  /* 120   Hz  - low-power, high-performance and normal modes */
#define IMU_ODR_XL_240_HZ     (0x07u)  /* 240   Hz  - low-power, high-performance and normal modes */
#define IMU_ODR_XL_480_HZ     (0x08u)  /* 480   Hz  - high-performance and normal modes            */
#define IMU_ODR_XL_960_HZ     (0x09u)  /* 960   Hz  - high-performance and normal modes            */
#define IMU_ODR_XL_1920_HZ    (0x0Au)  /* 1.92  kHz - high-performance and normal modes            */
#define IMU_ODR_XL_3840_HZ    (0x0Bu)  /* 3.84  kHz - high-performance mode                        */
#define IMU_ODR_XL_7680_HZ    (0x0Cu)  /* 7.68  kHz - high-performance mode                        */

/* Accelerometer operating mode selection */
#define IMU_CTRL_1_OP_MODE_XL_MSK        (0x70u)
#define IMU_OP_MODE_XL_HIGH_PERFORMANCE  (0x00u)
#define IMU_OP_MODE_XL_HIGH_ACCURACY_ODR (0x10u)
#define IMU_OP_MODE_XL_ODR_TRIGGERED     (0x30u)
#define IMU_OP_MODE_XL_LOW_POWER_1       (0x40u)  /* 2 mean */
#define IMU_OP_MODE_XL_LOW_POWER_2       (0x50u)  /* 4 mean */
#define IMU_OP_MODE_XL_LOW_POWER_3       (0x60u)  /* 8 mean */
#define IMU_OP_MODE_XL_NORMAL            (0x70u)

/* CTRL 2 (11h) -------------------------------*/
#define IMU_CTRL_2 (0x11u)

/* Gyroscope ODR selection */
#define IMU_CTRL_2_ODR_G_MSK (0x0Fu)
#define IMU_ODR_G_PWR_DOWN   (0x00u)  /* Gyroscope power-down                            */
#define IMU_ODR_G_7_5_HZ     (0x02u)  /* 7.5  Hz  - low-power and high-performance modes */
#define IMU_ODR_G_15_HZ      (0x03u)  /* 15   Hz  - low-power and high-performance modes */
#define IMU_ODR_G_30_HZ      (0x04u)  /* 30   Hz  - low-power and high-performance modes */
#define IMU_ODR_G_60_HZ      (0x05u)  /* 60   HZ  - low-power and high-performance modes */
#define IMU_ODR_G_120_HZ     (0x06u)  /* 120  HZ  - low-power and high-performance modes */
#define IMU_ODR_G_240_HZ     (0x07u)  /* 240  Hz  - low-power and high-performance modes */
#define IMU_ODR_G_480_HZ     (0x08u)  /* 480  Hz  - high-performance mode                */
#define IMU_ODR_G_960_HZ     (0x09u)  /* 960  Hz  - high-performance mode                */
#define IMU_ODR_G_1920_HZ    (0x0Au)  /* 1.92 kHz - high-performance mode                */
#define IMU_ODR_G_3840_HZ    (0x0Bu)  /* 3.84 kHz - high-performance mode                */
#define IMU_ODR_G_7680_HZ    (0x0Cu)  /* 7.68 kHz - high-performance mode                */

/* Gyroscope operating mode selection */
#define IMU_CTRL_2_OP_MODE_G_MSK        (0x70u)
#define IMU_OP_MODE_G_HIGH_PERFORMANCE  (0x00u)
#define IMU_OP_MODE_G_HIGH_ACCURACY_ODR (0x10u)
#define IMU_OP_MODE_G_ODR_TRIGGERED     (0x30u)
#define IMU_OP_MODE_G_SLEEP             (0x40u)
#define IMU_OP_MODE_G_LOW_POWER         (0x50u)

/* CTRL 3 (12h) -------------------------------*/
#define IMU_CTRL_3            (0x12u)
#define IMU_CTRL_3_SW_RES_MSK (1u << 0u) /* Note: this bit is cleared automatically after setting it to high */
#define IMU_CTRL_3_IF_INC_MSK (1u << 2u)
#define IMU_CTRL_3_BDU_MSK    (1u << 6u)
#define IMU_CTRL_3_BOOT_MSK   (1u << 7u)

/* CTRL 4 (13h) -------------------------------*/
#define IMU_CTRL_4                     (0x13u)
#define IMU_CTRL_4_INT_2_IN_LH_MSK     (1u << 0u)
#define IMU_CTRL_4_DRDY_PULSED_MSK     (1u << 1u)
#define IMU_CTRL_4_INT_2_DRDY_TEMP_MSK (1u << 2u)
#define IMU_CTRL_4_INT_2_DRDY_MASK_MSK (1u << 3u)
#define IMU_CTRL_4_INT_2_ON_INT1_MSK   (1u << 4u)

/* CTRL 5 (14h) -------------------------------*/
#define IMU_CTRL_5 (0x14u)

/* CTRL 6 (15h) -------------------------------*/
#define IMU_CTRL_6 (0x15u)

/* Gyroscope full scale selection */
#define IMU_CTRL_6_FS_G_MSK      (0x0Fu)
#define IMU_CTRL_6_FS_G_125_DPS  (0x00u)
#define IMU_CTRL_6_FS_G_250_DPS  (0x01u)
#define IMU_CTRL_6_FS_G_500_DPS  (0x02u)
#define IMU_CTRL_6_FS_G_1000_DPS (0x03u)
#define IMU_CTRL_6_FS_G_2000_DPS (0x04u)
#define IMU_CTRL_6_FS_G_4000_DPS (0x0Cu)

/* Gyroscope sensitivity per full scale [mdps/LSB] */
#define IMU_FS_G_125_DPS_SENS  (4.375f)
#define IMU_FS_G_250_DPS_SENS  (8.75f)
#define IMU_FS_G_500_DPS_SENS  (17.5f)
#define IMU_FS_G_1000_DPS_SENS (35.0f)
#define IMU_FS_G_2000_DPS_SENS (70.0f)
#define IMU_FS_G_4000_DPS_SENS (140.0f)

// todo: low-pass filter in future

/* CTRL 7 (16h) -------------------------------*/
#define IMU_CTRL_7 (0x16u)

/* CTRL 8 (17h) -------------------------------*/
#define IMU_CTRL_8 (0x17u)

/* Accelerometer full scale selection */
#define IMU_CTRL_8_FS_XL_MSK  (0x03u)
#define IMU_CTRL_8_FS_XL_2_G  (0x00u)
#define IMU_CTRL_8_FS_XL_4_G  (0x01u)
#define IMU_CTRL_8_FS_XL_8_G  (0x02u)
#define IMU_CTRL_8_FS_XL_16_G (0x03u)

/* Accelerometer sensitivity per full scale [mg/LSB] */
#define IMU_FS_XL_2_G_SENS  (0.061f)
#define IMU_FS_XL_4_G_SENS  (0.122f)
#define IMU_FS_XL_8_G_SENS  (0.244f)
#define IMU_FS_XL_16_G_SENS (0.488f)

// todo: low-pass filter in future

/* CTRL 9 (18h) -------------------------------*/
#define IMU_CTRL_9 (0x18u)

/* CTRL 10 (19h) ------------------------------*/
#define IMU_CTRL_10 (0x19u)

/* CTRL STATUS (1Ah) --------------------------*/
#define IMU_CTRL_STATUS (0x1Au)

/* First data block register (0x22h) ----------*/
#define IMU_DATA_FIRST_REG  (0x22u) /* Data block starts with: OUTX_L_G (22h) */
#define IMU_DATA_BUFFER_LEN (13u)

#endif //IMU_REGS_H
