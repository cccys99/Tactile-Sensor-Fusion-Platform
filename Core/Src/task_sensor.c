#include "task_sensor.h"
#include "cmsis_os.h"
#include "main.h"
#include "sys_def.h"
#include "mpu6050.h"
#include "bmp5.h"

#define ACCEL_SENSITIVITY 16384.0f 
#define GYRO_SENSITIVITY  16.4f  

// 导入外部硬件变量
extern struct bmp5_dev dev_s1, dev_s2, dev_s3, dev_s4, dev_s5, dev_s6, dev_s7, dev_s8, dev_s9, dev_s10, dev_s11, dev_s12;
extern struct bmp5_osr_odr_press_config osr_cfg_s1, osr_cfg_s2, osr_cfg_s3, osr_cfg_s4, osr_cfg_s5, osr_cfg_s6, osr_cfg_s7, osr_cfg_s8, osr_cfg_s9, osr_cfg_s10, osr_cfg_s11, osr_cfg_s12;
extern struct bmp5_sensor_data data_s1, data_s2, data_s3, data_s4, data_s5, data_s6, data_s7, data_s8, data_s9, data_s10, data_s11, data_s12;

extern uint16_t imu_addr1, imu_addr2, imu_addr3;
extern int16_t ax, ay, az, gx, gy, gz;
extern int16_t ax2, ay2, az2, gx2, gy2, gz2;
extern int16_t ax3, ay3, az3, gx3, gy3, gz3;
extern float AccX_g, AccY_g, AccZ_g, GyroX_dps, GyroY_dps, GyroZ_dps;
extern float AccX_g2, AccY_g2, AccZ_g2, GyroX_dps2, GyroY_dps2, GyroZ_dps2;
extern float AccX_g3, AccY_g3, AccZ_g3, GyroX_dps3, GyroY_dps3, GyroZ_dps3;

extern I2C_HandleTypeDef hi2c1, hi2c2, hi2c3;
extern float isr_current_force;
extern volatile uint8_t isr_force_updated;

extern osThreadId_t TxTaskHandle;

osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

void SensorTask_Init(void) {
  SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);
}

void StartSensorTask(void *argument) {
    uint8_t int_status_s1, int_status_s2, int_status_s3, int_status_s4;
    uint8_t int_status_s5, int_status_s6, int_status_s7, int_status_s8;
    uint8_t int_status_s9, int_status_s10, int_status_s11, int_status_s12;
      
  static uint32_t blink_counter = 0;
  // 获取绝对起点基准，确保时间戳不漂移
  uint32_t tick_start = osKernelGetTickCount();
  
    for(;;) {
      
        // 任务运行灯
        if (++blink_counter >= 200) { // 200 * 5ms = 1秒
            HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_9); 
            blink_counter = 0;
        }
        // 更新全局系统运行时间戳
        sys_health.sensor_task_tick++;

        // 1. 读取 BMP580 阵列
        if (bmp5_get_interrupt_status(&int_status_s1, &dev_s1) == BMP5_OK && (int_status_s1 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s1, &osr_cfg_s1, &dev_s1); }
        if (bmp5_get_interrupt_status(&int_status_s2, &dev_s2) == BMP5_OK && (int_status_s2 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s2, &osr_cfg_s2, &dev_s2); }
        if (bmp5_get_interrupt_status(&int_status_s3, &dev_s3) == BMP5_OK && (int_status_s3 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s3, &osr_cfg_s3, &dev_s3); }
        if (bmp5_get_interrupt_status(&int_status_s4, &dev_s4) == BMP5_OK && (int_status_s4 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s4, &osr_cfg_s4, &dev_s4); }
        
        if (bmp5_get_interrupt_status(&int_status_s5, &dev_s5) == BMP5_OK && (int_status_s5 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s5, &osr_cfg_s5, &dev_s5); }
        if (bmp5_get_interrupt_status(&int_status_s6, &dev_s6) == BMP5_OK && (int_status_s6 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s6, &osr_cfg_s6, &dev_s6); }
        if (bmp5_get_interrupt_status(&int_status_s7, &dev_s7) == BMP5_OK && (int_status_s7 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s7, &osr_cfg_s7, &dev_s7); }
        if (bmp5_get_interrupt_status(&int_status_s8, &dev_s8) == BMP5_OK && (int_status_s8 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s8, &osr_cfg_s8, &dev_s8); }
        
        if (bmp5_get_interrupt_status(&int_status_s9, &dev_s9) == BMP5_OK && (int_status_s9 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s9, &osr_cfg_s9, &dev_s9); }
        if (bmp5_get_interrupt_status(&int_status_s10, &dev_s10) == BMP5_OK && (int_status_s10 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s10, &osr_cfg_s10, &dev_s10); }
        if (bmp5_get_interrupt_status(&int_status_s11, &dev_s11) == BMP5_OK && (int_status_s11 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s11, &osr_cfg_s11, &dev_s11); }
        if (bmp5_get_interrupt_status(&int_status_s12, &dev_s12) == BMP5_OK && (int_status_s12 & BMP5_INT_ASSERTED_DRDY)) { bmp5_get_sensor_data(&data_s12, &osr_cfg_s12, &dev_s12); }

        // 2. 读取 MPU6050 运动学特征 (使用 ReadAll)
        // 手指 1
        if (imu_addr1 != 0) {
            if (HAL_OK == MPU6050_ReadAll(&hi2c1, imu_addr1, &ax, &ay, &az, &gx, &gy, &gz)) {
                AccX_g = ax / ACCEL_SENSITIVITY; AccY_g = ay / ACCEL_SENSITIVITY; AccZ_g = az / ACCEL_SENSITIVITY;
                GyroX_dps = gx / GYRO_SENSITIVITY; GyroY_dps = gy / GYRO_SENSITIVITY; GyroZ_dps = gz / GYRO_SENSITIVITY;
            }
        } else { AccX_g = 0; AccY_g = 0; AccZ_g = 0; GyroX_dps = 0; GyroY_dps = 0; GyroZ_dps = 0; }
        
        // 手指 2
        if (imu_addr2 != 0) {
            if (HAL_OK == MPU6050_ReadAll(&hi2c2, imu_addr2, &ax2, &ay2, &az2, &gx2, &gy2, &gz2)) {
                AccX_g2 = ax2 / ACCEL_SENSITIVITY; AccY_g2 = ay2 / ACCEL_SENSITIVITY; AccZ_g2 = az2 / ACCEL_SENSITIVITY;
                GyroX_dps2 = gx2 / GYRO_SENSITIVITY; GyroY_dps2 = gy2 / GYRO_SENSITIVITY; GyroZ_dps2 = gz2 / GYRO_SENSITIVITY;
            }
        } else { AccX_g2 = 0; AccY_g2 = 0; AccZ_g2 = 0; GyroX_dps2 = 0; GyroY_dps2 = 0; GyroZ_dps2 = 0; }
        
        // 手指 3
        if (imu_addr3 != 0) {
            if (HAL_OK == MPU6050_ReadAll(&hi2c3, imu_addr3, &ax3, &ay3, &az3, &gx3, &gy3, &gz3)) {
                AccX_g3 = ax3 / ACCEL_SENSITIVITY; AccY_g3 = ay3 / ACCEL_SENSITIVITY; AccZ_g3 = az3 / ACCEL_SENSITIVITY;
                GyroX_dps3 = gx3 / GYRO_SENSITIVITY; GyroY_dps3 = gy3 / GYRO_SENSITIVITY; GyroZ_dps3 = gz3 / GYRO_SENSITIVITY;
            }
        } else { AccX_g3 = 0; AccY_g3 = 0; AccZ_g3 = 0; GyroX_dps3 = 0; GyroY_dps3 = 0; GyroZ_dps3 = 0; }
        
        // 3. 通知通信任务可以发数据了
        osThreadFlagsSet(TxTaskHandle, 0x01);
        osDelay(1);
    }
}
