#include "imu_driver.h"
#include <string.h>

/* stm32 i2c handle from cubemx */
#ifndef MOCK_STM32
#include "stm32f4xx_hal.h"
extern I2C_HandleTypeDef hi2c1;
#else
// stub definitions for local compilation on pc
#define HAL_OK 0
typedef int I2C_HandleTypeDef;
int hi2c1 = 0;
int HAL_I2C_Mem_Write(I2C_HandleTypeDef* h, uint16_t dev, uint16_t mem, uint16_t sz, uint8_t* p, uint16_t len, uint32_t to) { return HAL_OK; }
int HAL_I2C_Mem_Read(I2C_HandleTypeDef* h, uint16_t dev, uint16_t mem, uint16_t sz, uint8_t* p, uint16_t len, uint32_t to) { return HAL_OK; }
void HAL_Delay(uint32_t ms) {}
#endif

uint8_t IMU_Init(void) {
    uint8_t temp_reg = 0;
    uint8_t error_status = 0;

    // wake up mpu6050 (disable sleep mode)
    temp_reg = 0x00;
    error_status |= HAL_I2C_Mem_Write(&hi2c1, MPU6050_I2C_ADDR, MPU6050_PWR_MGMT_1, 1, &temp_reg, 1, 100);

    // sample rate divider = 7 (8khz / (1 + 7) = 1khz)
    temp_reg = 0x07;
    error_status |= HAL_I2C_Mem_Write(&hi2c1, MPU6050_I2C_ADDR, MPU6050_SMPLRT_DIV, 1, &temp_reg, 1, 100);

    // configure dlpf (44hz bandwidth)
    temp_reg = 0x03;
    error_status |= HAL_I2C_Mem_Write(&hi2c1, MPU6050_I2C_ADDR, MPU6050_CONFIG, 1, &temp_reg, 1, 100);

    // gyro full scale +/- 250 deg/s
    temp_reg = 0x00;
    error_status |= HAL_I2C_Mem_Write(&hi2c1, MPU6050_I2C_ADDR, MPU6050_GYRO_CONFIG, 1, &temp_reg, 1, 100);

    // accel full scale +/- 2g
    temp_reg = 0x00;
    error_status |= HAL_I2C_Mem_Write(&hi2c1, MPU6050_I2C_ADDR, MPU6050_ACCEL_CONFIG, 1, &temp_reg, 1, 100);

    // enable data ready interrupt
    temp_reg = 0x01;
    error_status |= HAL_I2C_Mem_Write(&hi2c1, MPU6050_I2C_ADDR, MPU6050_INT_ENABLE, 1, &temp_reg, 1, 100);

    return (error_status == HAL_OK) ? 0 : 1;
}

void IMU_Calibrate(IMU_Calibration_t* cal) {
    int32_t sum_ax = 0, sum_ay = 0, sum_az = 0;
    int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
    uint8_t buffer[14];
    int16_t raw_ax, raw_ay, raw_az;
    int16_t raw_gx, raw_gy, raw_gz;

    memset(cal, 0, sizeof(IMU_Calibration_t));

    // take averages when drone is static to find offsets
    for (int i = 0; i < IMU_CALIBRATION_SAMPLES; i++) {
        if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_I2C_ADDR, MPU6050_ACCEL_XOUT_H, 1, buffer, 14, 100) == HAL_OK) {
            raw_ax = (int16_t)((buffer[0] << 8) | buffer[1]);
            raw_ay = (int16_t)((buffer[2] << 8) | buffer[3]);
            raw_az = (int16_t)((buffer[4] << 8) | buffer[5]);
            
            raw_gx = (int16_t)((buffer[8] << 8) | buffer[9]);
            raw_gy = (int16_t)((buffer[10] << 8) | buffer[11]);
            raw_gz = (int16_t)((buffer[12] << 8) | buffer[13]);

            sum_ax += raw_ax;
            sum_ay += raw_ay;
            sum_az += raw_az;
            sum_gx += raw_gx;
            sum_gy += raw_gy;
            sum_gz += raw_gz;
        }
        HAL_Delay(2);
    }

    cal->ax_offset = (float)sum_ax / IMU_CALIBRATION_SAMPLES;
    cal->ay_offset = (float)sum_ay / IMU_CALIBRATION_SAMPLES;
    // z axis has 1g gravity (16384 lsb)
    cal->az_offset = ((float)sum_az / IMU_CALIBRATION_SAMPLES) - 16384.0f; 

    cal->gx_offset = (float)sum_gx / IMU_CALIBRATION_SAMPLES;
    cal->gy_offset = (float)sum_gy / IMU_CALIBRATION_SAMPLES;
    cal->gz_offset = (float)sum_gz / IMU_CALIBRATION_SAMPLES;
}

uint8_t IMU_Read_Data(IMU_Data_t* data, const IMU_Calibration_t* cal) {
    uint8_t buffer[14];
    
    // read 14 registers (accel, temp, gyro)
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_I2C_ADDR, MPU6050_ACCEL_XOUT_H, 1, buffer, 14, 50) != HAL_OK) {
        return 1;
    }

    // reconstruct 16bit ints
    int16_t raw_ax = (int16_t)((buffer[0] << 8) | buffer[1]);
    int16_t raw_ay = (int16_t)((buffer[2] << 8) | buffer[3]);
    int16_t raw_az = (int16_t)((buffer[4] << 8) | buffer[5]);
    
    int16_t raw_temp = (int16_t)((buffer[6] << 8) | buffer[7]);
    
    int16_t raw_gx = (int16_t)((buffer[8] << 8) | buffer[9]);
    int16_t raw_gy = (int16_t)((buffer[10] << 8) | buffer[11]);
    int16_t raw_gz = (int16_t)((buffer[12] << 8) | buffer[13]);

    // apply calibration and scales: accel scale 16384, gyro scale 131
    data->ax = ((float)raw_ax - cal->ax_offset) / 16384.0f;
    data->ay = ((float)raw_ay - cal->ay_offset) / 16384.0f;
    data->az = ((float)raw_az - cal->az_offset) / 16384.0f;

    // temp in celsius (from datasheet)
    data->temp = ((float)raw_temp / 340.0f) + 36.53f;

    data->gx = ((float)raw_gx - cal->gx_offset) / 131.0f;
    data->gy = ((float)raw_gy - cal->gy_offset) / 131.0f;
    data->gz = ((float)raw_gz - cal->gz_offset) / 131.0f;

    return 0;
}
