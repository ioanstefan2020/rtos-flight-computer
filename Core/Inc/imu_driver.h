#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <stdint.h>

// MPU6050 Registers
#define MPU6050_I2C_ADDR         0x68 << 1
#define MPU6050_SMPLRT_DIV       0x19
#define MPU6050_CONFIG           0x1A
#define MPU6050_GYRO_CONFIG      0x1B
#define MPU6050_ACCEL_CONFIG     0x1C
#define MPU6050_INT_ENABLE       0x38
#define MPU6050_ACCEL_XOUT_H     0x3B
#define MPU6050_PWR_MGMT_1       0x6B
#define MPU6050_WHO_AM_I         0x75

// Calibration settings
#define IMU_CALIBRATION_SAMPLES  500

typedef struct {
    float ax, ay, az; // Accelerations (g)
    float gx, gy, gz; // Angular rates (deg/s)
    float temp;       // Temperature (Celsius)
} IMU_Data_t;

typedef struct {
    float ax_offset, ay_offset, az_offset;
    float gx_offset, gy_offset, gz_offset;
} IMU_Calibration_t;

/**
 * @brief Initializes the MPU6050 IMU sensor.
 * Sets sample rate, gyro/accel scale limits, and wakes up the device.
 * @return 0 on success, non-zero error code on failure.
 */
uint8_t IMU_Init(void);

/**
 * @brief Computes calibration offsets by averaging static measurements.
 * @param cal Pointer to calibration structure to hold calculated offsets.
 */
void IMU_Calibrate(IMU_Calibration_t* cal);

/**
 * @brief Reads raw sensor values via I2C DMA and updates standard units.
 * @param data Pointer to data structure to store readings.
 * @param cal Pointer to offsets to subtract from raw gyroscope readings.
 * @return 0 on success, non-zero on I2C communication error.
 */
uint8_t IMU_Read_Data(IMU_Data_t* data, const IMU_Calibration_t* cal);

#endif // IMU_DRIVER_H
