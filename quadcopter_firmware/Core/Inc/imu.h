#ifndef IMU_H
#define IMU_H

typedef enum {
    IMU_OK = 0,
    IMU_ERR_SPI,
    IMU_ERR_WHO_AM_I,
    IMU_ERR_CHECK,
    IMU_ERR_TIMEOUT,
} imu_status_t;

imu_status_t imu_init(void);

#endif //IMU_H
