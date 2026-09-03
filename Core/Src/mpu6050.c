#include "mpu6050.h"
#include <stdio.h>

/**
  * @brief  带有动态地址传入的 MPU6050 初始化函数
  * @param  hi2c: I2C句柄指针 (如 &hi2c1, &hi2c2)
  * @param  addr: 动态嗅探到的物理地址 (0xD0 或 0xD2)
  * @retval HAL_StatusTypeDef
  */
HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c, uint16_t addr)
{ 
  uint8_t data;
  HAL_StatusTypeDef status = HAL_OK; 

  // 1. 发送硬件复位
  data = 0x80;
  status |= HAL_I2C_Mem_Write(hi2c, addr, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);
  HAL_Delay(100);
  
  // 2. 唤醒MPU6050
  data = 0x01; // 使用 X轴陀螺仪作为时钟参考 (比默认内部时钟稳)
  status |= HAL_I2C_Mem_Write(hi2c, addr, MPU6050_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 3. 设置采样率分频 (目标 200Hz -> SMPLRT_DIV = 4)
  data = 0x04; 
  status |= HAL_I2C_Mem_Write(hi2c, addr, MPU6050_SMPLRT_DIV, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 4. 配置 DLPF (低通滤波)
  data = 0x03; 
  status |= HAL_I2C_Mem_Write(hi2c, addr, MPU6050_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 5. 配置陀螺仪量程 (±2000 dps 极其适合灵巧手快速摆动)
  data = 0x18; 
  status |= HAL_I2C_Mem_Write(hi2c, addr, MPU6050_GYRO_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 6. 配置加速度计量程 (±2g 保持高灵敏度用于接触摩擦检测)
  data = 0x00;
  status |= HAL_I2C_Mem_Write(hi2c, addr, MPU6050_ACCEL_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 7. 使能中断 (Data Ready)
  data = 0x01;
  status |= HAL_I2C_Mem_Write(hi2c, addr, MPU6050_INT_ENABLE, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
  
  return status;
}

/**
  * @brief  带有动态地址传入与控制台调试打印的初始化函数
  */
HAL_StatusTypeDef MPU6050_Init_Debug(I2C_HandleTypeDef *hi2c, uint16_t addr)
{ 
    uint8_t data;
    HAL_StatusTypeDef status;

    printf("\r\n--- Starting MPU6050 Init Sequence (Addr: 0x%02X) ---\r\n", addr);

    // 1. 发送硬件复位
    data = 0x80;
    status = HAL_I2C_Mem_Write(hi2c, addr, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);
    if (status != HAL_OK) {
        printf("[FAIL] Step 1: Hardware Reset (Error Code: %d)\r\n", status);
        return status;
    }
    printf("[OK] Step 1: Hardware Reset\r\n");
    HAL_Delay(100); // 复位后必须等待内部状态机稳定
    
    // 2. 唤醒MPU6050
    data = 0x01; 
    status = HAL_I2C_Mem_Write(hi2c, addr, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);
    if (status != HAL_OK) {
        printf("[FAIL] Step 2: Wake Up (Error Code: %d)\r\n", status);
        return status;
    }
    printf("[OK] Step 2: Wake Up\r\n");

    // 3. 设置采样率分频
    data = 0x04; 
    status = HAL_I2C_Mem_Write(hi2c, addr, MPU6050_SMPLRT_DIV, 1, &data, 1, 100);
    if (status != HAL_OK) {
        printf("[FAIL] Step 3: Sample Rate (Error Code: %d)\r\n", status);
        return status;
    }
    printf("[OK] Step 3: Sample Rate\r\n");

    // 4. 配置 DLPF
    data = 0x03; 
    status = HAL_I2C_Mem_Write(hi2c, addr, MPU6050_CONFIG, 1, &data, 1, 100);
    if (status != HAL_OK) {
        printf("[FAIL] Step 4: DLPF Config (Error Code: %d)\r\n", status);
        return status;
    }
    printf("[OK] Step 4: DLPF Config\r\n");

    // 5. 配置陀螺仪量程
    data = 0x18; 
    status = HAL_I2C_Mem_Write(hi2c, addr, MPU6050_GYRO_CONFIG, 1, &data, 1, 100);
    if (status != HAL_OK) {
        printf("[FAIL] Step 5: Gyro Config (Error Code: %d)\r\n", status);
        return status;
    }
    printf("[OK] Step 5: Gyro Config\r\n");

    // 6. 配置加速度计量程
    data = 0x00;
    status = HAL_I2C_Mem_Write(hi2c, addr, MPU6050_ACCEL_CONFIG, 1, &data, 1, 100);
    if (status != HAL_OK) {
        printf("[FAIL] Step 6: Accel Config (Error Code: %d)\r\n", status);
        return status;
    }
    printf("[OK] Step 6: Accel Config\r\n");

    // 7. 使能中断
    data = 0x01;
    status = HAL_I2C_Mem_Write(hi2c, addr, MPU6050_INT_ENABLE, 1, &data, 1, 100);
    if (status != HAL_OK) {
        printf("[FAIL] Step 7: Interrupt Enable (Error Code: %d)\r\n", status);
        return status;
    }
    printf("[OK] Step 7: Interrupt Enable\r\n");
    
    printf("--- MPU6050 Init SUCCESS! ---\r\n");
    return HAL_OK;
}

/**
  * @brief  指定物理地址读取加速度计原始数据
  */
HAL_StatusTypeDef MPU6050_ReadAccel(I2C_HandleTypeDef *hi2c, uint16_t addr, int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buffer[6];

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(hi2c, addr, MPU6050_ACCEL_XOUT_H, 
                                                I2C_MEMADD_SIZE_8BIT, buffer, 6, MPU6050_READ_TIMEOUT_MS);
    
    if (status == HAL_OK) // 只有在成功时才拼接数据，规避无效抖动
    {
        *ax = (int16_t)((buffer[0] << 8) | buffer[1]);
        *ay = (int16_t)((buffer[2] << 8) | buffer[3]);
        *az = (int16_t)((buffer[4] << 8) | buffer[5]);
    }
    
    return status;
}

/**
  * @brief  指定物理地址读取陀螺仪原始数据 (已增加 HAL_OK 校验保护)
  */
HAL_StatusTypeDef MPU6050_ReadGyro(I2C_HandleTypeDef *hi2c, uint16_t addr, int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buffer[6];

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(hi2c, addr, MPU6050_GYRO_XOUT_H, 
                                                I2C_MEMADD_SIZE_8BIT, buffer, 6, MPU6050_READ_TIMEOUT_MS);

    if (status == HAL_OK) // 核心修复：规避总线忙或错位时的突变杂波
    {
        *gx = (int16_t)((buffer[0] << 8) | buffer[1]);
        *gy = (int16_t)((buffer[2] << 8) | buffer[3]);
        *gz = (int16_t)((buffer[4] << 8) | buffer[5]);
    }

    return status;
}

HAL_StatusTypeDef MPU6050_ReadAll(I2C_HandleTypeDef *hi2c, uint16_t addr, int16_t *ax, int16_t *ay, int16_t *az, int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buffer[14];
    // 连续读取 14 字节：Accel(6) + Temp(2) + Gyro(6)。
    // 400 kHz 正常总线时间远小于 2 ms；异常时尽快返回并让本帧带错误位图。
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(hi2c, addr, 0x3B, I2C_MEMADD_SIZE_8BIT,
                                                buffer, 14, MPU6050_READ_TIMEOUT_MS);
    
    if (status == HAL_OK) {
        *ax = (int16_t)((buffer[0] << 8) | buffer[1]);
        *ay = (int16_t)((buffer[2] << 8) | buffer[3]);
        *az = (int16_t)((buffer[4] << 8) | buffer[5]);
        *gx = (int16_t)((buffer[8] << 8) | buffer[9]);
        *gy = (int16_t)((buffer[10] << 8) | buffer[11]);
        *gz = (int16_t)((buffer[12] << 8) | buffer[13]);
    }
    return status;
}
