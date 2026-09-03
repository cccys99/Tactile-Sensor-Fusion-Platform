#ifndef __MPU6050_H
#define __MPU6050_H

#include "i2c.h"

#define MPU6050_ADDR		      0xD2

/* 初始化允许较长等待；采集阶段必须在一个 5 ms 周期内返回。 */
#define MPU6050_INIT_TIMEOUT_MS  100U
#define MPU6050_READ_TIMEOUT_MS  2U

#define	MPU6050_SMPLRT_DIV		0x19
#define	MPU6050_CONFIG			  0x1A
#define	MPU6050_GYRO_CONFIG		0x1B
#define	MPU6050_ACCEL_CONFIG	0x1C

#define MPU6050_INT_ENABLE    0x38
#define	MPU6050_ACCEL_XOUT_H	0x3B
#define	MPU6050_ACCEL_XOUT_L	0x3C
#define	MPU6050_ACCEL_YOUT_H	0x3D
#define	MPU6050_ACCEL_YOUT_L	0x3E
#define	MPU6050_ACCEL_ZOUT_H	0x3F
#define	MPU6050_ACCEL_ZOUT_L	0x40
#define	MPU6050_TEMP_OUT_H		0x41
#define	MPU6050_TEMP_OUT_L		0x42
#define	MPU6050_GYRO_XOUT_H		0x43
#define	MPU6050_GYRO_XOUT_L		0x44
#define	MPU6050_GYRO_YOUT_H		0x45
#define	MPU6050_GYRO_YOUT_L		0x46
#define	MPU6050_GYRO_ZOUT_H		0x47
#define	MPU6050_GYRO_ZOUT_L		0x48

#define	MPU6050_PWR_MGMT_1		0x6B
#define	MPU6050_PWR_MGMT_2		0x6C
#define	MPU6050_WHO_AM_I		  0x75

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c, uint16_t addr);
HAL_StatusTypeDef MPU6050_ReadAccel(I2C_HandleTypeDef *hi2c, uint16_t addr, int16_t *ax, int16_t *ay, int16_t *az);
HAL_StatusTypeDef MPU6050_ReadGyro(I2C_HandleTypeDef *hi2c, uint16_t addr, int16_t *gx, int16_t *gy, int16_t *gz);
HAL_StatusTypeDef MPU6050_ReadAll(I2C_HandleTypeDef *hi2c, uint16_t addr, int16_t *ax, int16_t *ay, int16_t *az, int16_t *gx, int16_t *gy, int16_t *gz);
HAL_StatusTypeDef MPU6050_Init_Debug(I2C_HandleTypeDef *hi2c, uint16_t addr);
#endif
