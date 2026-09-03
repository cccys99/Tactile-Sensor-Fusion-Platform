#include "task_sensor.h"
#include "cmsis_os.h"
#include "main.h"
#include "sys_def.h"
#include "mpu6050.h"
#include "bmp5.h"
#include "FreeRTOS.h"
#include "task.h"

#define ACCEL_SENSITIVITY 16384.0f
#define GYRO_SENSITIVITY  16.4f

extern struct bmp5_dev dev_s1, dev_s2, dev_s3, dev_s4, dev_s5, dev_s6, dev_s7, dev_s8, dev_s9, dev_s10, dev_s11, dev_s12;
extern struct bmp5_osr_odr_press_config osr_cfg_s1, osr_cfg_s2, osr_cfg_s3, osr_cfg_s4, osr_cfg_s5, osr_cfg_s6, osr_cfg_s7, osr_cfg_s8, osr_cfg_s9, osr_cfg_s10, osr_cfg_s11, osr_cfg_s12;
extern struct bmp5_sensor_data data_s1, data_s2, data_s3, data_s4, data_s5, data_s6, data_s7, data_s8, data_s9, data_s10, data_s11, data_s12;
extern uint16_t imu_addr1, imu_addr2, imu_addr3;
extern I2C_HandleTypeDef hi2c1, hi2c2, hi2c3;

osMessageQueueId_t sample_queue;
osThreadId_t SensorTaskHandle;

const osThreadAttr_t SensorTask_attributes = {
    .name = "SensorTask",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityHigh,
};

void SampleQueue_Init(void)
{
    /* 队列复制整帧，UART 发送任务不会与采集任务同时访问同一份可变数据。 */
    sample_queue = osMessageQueueNew(SAMPLE_QUEUE_DEPTH, sizeof(MultiModalFrame_t), NULL);
    if (sample_queue == NULL) {
        Error_Handler();
    }
}

void SensorTask_Init(void)
{
    SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);
    if (SensorTaskHandle == NULL) {
        Error_Handler();
    }
}

void StartSensorTask(void *argument)
{
    struct bmp5_dev *bmp_devs[12] = {
        &dev_s1, &dev_s2, &dev_s3, &dev_s4, &dev_s5, &dev_s6,
        &dev_s7, &dev_s8, &dev_s9, &dev_s10, &dev_s11, &dev_s12
    };
    struct bmp5_osr_odr_press_config *bmp_cfgs[12] = {
        &osr_cfg_s1, &osr_cfg_s2, &osr_cfg_s3, &osr_cfg_s4,
        &osr_cfg_s5, &osr_cfg_s6, &osr_cfg_s7, &osr_cfg_s8,
        &osr_cfg_s9, &osr_cfg_s10, &osr_cfg_s11, &osr_cfg_s12
    };
    struct bmp5_sensor_data *bmp_data[12] = {
        &data_s1, &data_s2, &data_s3, &data_s4, &data_s5, &data_s6,
        &data_s7, &data_s8, &data_s9, &data_s10, &data_s11, &data_s12
    };
    I2C_HandleTypeDef *imu_i2c[3] = {&hi2c1, &hi2c2, &hi2c3};
    uint16_t *imu_addr[3] = {&imu_addr1, &imu_addr2, &imu_addr3};
    uint32_t sequence = 0U;
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)argument;
    for (;;) {
        MultiModalFrame_t frame = {0};
        TickType_t cycle_start = xTaskGetTickCount();
        uint8_t drdy_status;
        uint32_t i;

        /* 记录采集时刻，而不是后续 UART 开始发送的时刻。 */
        frame.timestamp_ms = (uint32_t)cycle_start;
        frame.sequence = sequence++;
        frame.deadline_miss_count = sys_health.deadline_miss_count;
        frame.queue_overflow_count = sys_health.queue_overflow_count;
        frame.uart_dma_error_count = sys_health.uart_dma_error_count;

        for (i = 0U; i < 12U; ++i) {
            if ((bmp5_get_interrupt_status(&drdy_status, bmp_devs[i]) != BMP5_OK) ||
                ((drdy_status & BMP5_INT_ASSERTED_DRDY) == 0U) ||
                (bmp5_get_sensor_data(bmp_data[i], bmp_cfgs[i], bmp_devs[i]) != BMP5_OK)) {
                frame.bmp_error_mask |= (uint16_t)(1U << i);
            }
            frame.pressure_pa[i] = bmp_data[i]->pressure;
        }

        for (i = 0U; i < 3U; ++i) {
            int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz;
            if ((*imu_addr[i] == 0U) ||
                (MPU6050_ReadAll(imu_i2c[i], *imu_addr[i], &raw_ax, &raw_ay, &raw_az,
                                 &raw_gx, &raw_gy, &raw_gz) != HAL_OK)) {
                frame.imu_error_mask |= (uint8_t)(1U << i);
                continue;
            }
            frame.accel_g[i][0] = raw_ax / ACCEL_SENSITIVITY;
            frame.accel_g[i][1] = raw_ay / ACCEL_SENSITIVITY;
            frame.accel_g[i][2] = raw_az / ACCEL_SENSITIVITY;
            frame.gyro_dps[i][0] = raw_gx / GYRO_SENSITIVITY;
            frame.gyro_dps[i][1] = raw_gy / GYRO_SENSITIVITY;
            frame.gyro_dps[i][2] = raw_gz / GYRO_SENSITIVITY;
        }

        /* 队列满时丢弃本帧并计数，不能悄悄覆盖旧数据。 */
        if (osMessageQueuePut(sample_queue, &frame, 0U, 0U) != osOK) {
            sys_health.queue_overflow_count++;
        }
        sys_health.sensor_task_tick++;
        if ((xTaskGetTickCount() - cycle_start) > pdMS_TO_TICKS(SAMPLE_PERIOD_MS)) {
            sys_health.deadline_miss_count++;
        }

        /* 绝对周期调度：读取耗时不会累积到下一次 5 ms 周期中。 */
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}
