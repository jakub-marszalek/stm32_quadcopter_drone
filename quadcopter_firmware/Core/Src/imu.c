// Copyright

/* Includes ------------------------------------------------------------------*/
#include "imu.h"
#include "imu_regs.h"
#include "spi.h"
#include "main.h"

/* Defines -------------------------------------------------------------------*/
#define RW_TIMEOUT_MS       (10)
#define SW_RESET_TIMEOUT_MS (10)

/* Sensor configuration used by the drone */
#define IMU_CFG_GYRO_FS       (IMU_CTRL_6_FS_G_2000_DPS)
#define IMU_CFG_GYRO_SENS     (IMU_FS_G_2000_DPS_SENS)
#define IMU_CFG_GYRO_ODR      (IMU_ODR_G_1920_HZ)
#define IMU_CFG_GYRO_OP_MODE  (IMU_OP_MODE_G_HIGH_PERFORMANCE)
#define IMU_CFG_ACCEL_FS      (IMU_CTRL_8_FS_XL_16_G)
#define IMU_CFG_ACCEL_SENS    (IMU_FS_XL_16_G_SENS)
#define IMU_CFG_ACCEL_ODR     (IMU_ODR_XL_1920_HZ)
#define IMU_CFG_ACCEL_OP_MODE (IMU_OP_MODE_XL_HIGH_PERFORMANCE)

/* Private functions ---------------------------------------------------------*/
/**
  * @brief   Pulls SPI1 CS to LOW.
  * @retval  None
  */
static void set_cs_low(void) { HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET); }

/**
  * @brief   Sets SPI1 CS to HIGH.
  * @retval  None
  */
static void set_cs_high(void) { HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET); }

/**
  * @brief   Reads a single IMU register over blocking SPI.
  *
  * @param   reg    Register address
  * @param   value  Address of the output variable
  *
  * @retval  HAL_OK       Success.
  * @retval  HAL_ERROR    SPI error.
  * @retval  HAL_BUSY     SPI peripheral busy.
  * @retval  HAL_TIMEOUT  No response within timeout interval.
  *
  * @note    Do not call from ISR (relies on SysTick). On failure, *value is left unchanged.
  */
static HAL_StatusTypeDef imu_reg_read(const uint8_t reg, uint8_t* value)
{
    const uint8_t tx_buf[2] = {reg | IMU_READ_BIT, IMU_DUMMY_BYTE};
    uint8_t rx_buf[2];

    set_cs_low();
    const HAL_StatusTypeDef ret = HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 2, RW_TIMEOUT_MS);
    set_cs_high();

    if (ret == HAL_OK) {
        *value = rx_buf[1];
    }
    return ret;
}

/**
  * @brief   Writes a value to single IMU register over blocking SPI.
  *
  * @param   reg    Register address
  * @param   value  Value to write
  *
  * @retval  HAL_OK       Data successfully sent.
  * @retval  HAL_ERROR    SPI error.
  * @retval  HAL_BUSY     SPI peripheral busy.
  * @retval  HAL_TIMEOUT  SPI transfer did not complete within timeout interval.
  *
  * @note    Do not call from ISR (relies on SysTick).
  */
static HAL_StatusTypeDef imu_reg_write(const uint8_t reg, const uint8_t value)
{
    const uint8_t tx_buf[2] = {reg & IMU_ADDR_MASK, value};
    uint8_t rx_buf[2];

    set_cs_low();
    const HAL_StatusTypeDef ret = HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 2, RW_TIMEOUT_MS);
    set_cs_high();

    return ret;
}

/**
  * @brief   Writes a value to a register and verifies it by reading it back.
  *
  * @param   reg    Register address
  * @param   mask   Bitmask selecting which bits are compared (1 - compare, 0 - ignore)
  * @param   value  Value to write
  *
  * @retval  IMU_OK         Success.
  * @retval  IMU_ERR_SPI    SPI transfer failure.
  * @retval  IMU_ERR_CHECK  Readback differs from the written value within the bitmask.
  *
  * @note    Do not call from ISR (relies on SysTick).
  */
static imu_status_t imu_reg_write_check(const uint8_t reg, const uint8_t mask, const uint8_t value)
{
    HAL_StatusTypeDef ret = imu_reg_write(reg, value);
    if (ret != HAL_OK) {
        return IMU_ERR_SPI;
    }

    uint8_t readback;
    ret = imu_reg_read(reg, &readback);
    if (ret != HAL_OK) {
        return IMU_ERR_SPI;
    }

    return (readback & mask) == (value & mask) ? IMU_OK : IMU_ERR_CHECK;
}

/**
  * @brief   Updates a value of register and verifies it by reading it back.
  *
  * @param   reg    Register address
  * @param   mask   Bitmask selecting which bits are compared and verified (1 - compare, 0 - ignore)
  * @param   value  New value of bits within mask
  *
  * @retval  IMU_OK         Success.
  * @retval  IMU_ERR_SPI    SPI transfer failure.
  * @retval  IMU_ERR_CHECK  Readback differs from the updated value within bitmask.
  *
  * @note    Do not call from ISR (relies on SysTick).
  */
static imu_status_t imu_reg_update_check(const uint8_t reg, const uint8_t mask, const uint8_t value)
{
    uint8_t current_value;
    HAL_StatusTypeDef ret = imu_reg_read(reg, &current_value);
    if (ret != HAL_OK) {
        return IMU_ERR_SPI;
    }

    const uint8_t update_value = (uint8_t)((current_value & ~mask) | (value & mask));
    ret = imu_reg_write(reg, update_value);
    if (ret != HAL_OK) {
        return IMU_ERR_SPI;
    }

    uint8_t readback;
    ret = imu_reg_read(reg, &readback);
    if (ret != HAL_OK) {
        return IMU_ERR_SPI;
    }

    return (readback & mask) == (value & mask) ? IMU_OK : IMU_ERR_CHECK;
}

/**
  * @brief   Waits until all bits from the mask are cleared.
  *
  * @param   reg      Register address
  * @param   mask     Bitmask selecting which bits should be cleared.
  * @param   timeout  Timeout interval in ms.
  *
  * @retval  IMU_OK           Selected bits cleared.
  * @retval  IMU_ERR_SPI      SPI transfer failure.
  * @retval  IMU_ERR_TIMEOUT  Bits did not clear.
  *
  * @note    Do not call from ISR (relies on SysTick).
  */
static imu_status_t imu_wait_for_bits_to_clear(const uint8_t reg, const uint8_t mask, const uint32_t timeout)
{
    const uint32_t start_tick = HAL_GetTick();
    uint8_t value;

    do {
        const HAL_StatusTypeDef ret = imu_reg_read(reg, &value);
        if (ret != HAL_OK) {
            return IMU_ERR_SPI;
        }

        if ((value & mask) == 0U) {
            return IMU_OK;
        }
    } while (HAL_GetTick() - start_tick < timeout);

    return IMU_ERR_TIMEOUT;
}

/* Public functions ----------------------------------------------------------*/
imu_status_t imu_init(void)
{
    /* read WHO_AM_I register */
    uint8_t whoami;
    HAL_StatusTypeDef ret = imu_reg_read(IMU_WHO_AM_I, &whoami);
    if (ret != HAL_OK) {
        return IMU_ERR_SPI;
    }

    if (whoami != IMU_WHO_AM_I_VAL) {
        return IMU_ERR_WHO_AM_I;
    }

    /* perform the sensor software reset */
    ret = imu_reg_write(IMU_CTRL_3, IMU_CTRL_3_SW_RES_MSK);
    if (ret != HAL_OK) {
        return IMU_ERR_SPI;
    }

    imu_status_t status = imu_wait_for_bits_to_clear(
        IMU_CTRL_3,
        IMU_CTRL_3_SW_RES_MSK,
        SW_RESET_TIMEOUT_MS
    );
    if (status != IMU_OK) {
        return status;
    }

    /* sensor interface configuration - disable i2c and leave other bits on default value (0) */
    status = imu_reg_write_check(IMU_IF_CFG, IMU_ALL_BITS_MSK, IMU_IF_CFG_I2C_I3C_DIS_MSK);
    if (status != IMU_OK) {
        return status;
    }

    /* enable address auto increment and block data update */
    const uint8_t ctrl_3_conf = IMU_CTRL_3_IF_INC_MSK | IMU_CTRL_3_BDU_MSK;
    status = imu_reg_update_check(IMU_CTRL_3, ctrl_3_conf, ctrl_3_conf);
    if (status != IMU_OK) {
        return status;
    }

    /* gyroscope full-scale selection */
    status = imu_reg_update_check(IMU_CTRL_6, IMU_CTRL_6_FS_G_MSK, IMU_CFG_GYRO_FS);
    if (status != IMU_OK) {
        return status;
    }

    /* accelerometer full-scale selection */
    status = imu_reg_update_check(IMU_CTRL_8, IMU_CTRL_8_FS_XL_MSK, IMU_CFG_ACCEL_FS);
    if (status != IMU_OK) {
        return status;
    }

    /* enable gyroscope data ready interrupt on INT2 pin */
    status = imu_reg_update_check(IMU_INT_2_CTRL, IMU_ALL_BITS_MSK, IMU_INT_2_DRDY_G_MSK);
    if (status != IMU_OK) {
        return status;
    }

    /* enable pulsed data-ready mode and masking interrupts until filter settling ends */
    const uint8_t ctrl_4_conf_value = IMU_CTRL_4_DRDY_PULSED_MSK | IMU_CTRL_4_INT_2_DRDY_MASK_MSK;
    status = imu_reg_update_check(IMU_CTRL_4, IMU_ALL_BITS_MSK, ctrl_4_conf_value);
    if (status != IMU_OK) {
        return status;
    }

    // TODO: Set digital filters - in future

    /* set gyro ODR and operating mode */
    const uint8_t ctrl_2_conf_value = IMU_CFG_GYRO_ODR | IMU_CFG_GYRO_OP_MODE;
    status = imu_reg_update_check(IMU_CTRL_2, IMU_ALL_BITS_MSK, ctrl_2_conf_value);
    if (status != IMU_OK) {
        return status;
    }

    /* set acc ODR and operating mode */
    const uint8_t ctrl_1_conf_value = IMU_CFG_ACCEL_ODR | IMU_CFG_ACCEL_OP_MODE;
    status = imu_reg_update_check(IMU_CTRL_1, IMU_ALL_BITS_MSK, ctrl_1_conf_value);
    if (status != IMU_OK) {
        return status;
    }

    return IMU_OK;
}
