#ifndef __SYS_DEF_H
#define __SYS_DEF_H

#include <stdint.h>
#include "cmsis_os.h"

#define SAMPLE_PERIOD_MS       5U
#define SAMPLE_QUEUE_DEPTH     8U
#define UART_TX_DONE_FLAG      0x02U
#define UART_TX_ERROR_FLAG     0x04U
#define UART_TX_TIMEOUT_MS     20U

typedef struct {
    uint32_t sensor_task_tick;
    uint32_t tx_task_tick;
    uint32_t deadline_miss_count;
    uint32_t queue_overflow_count;
    uint32_t uart_dma_error_count;
    uint8_t is_system_running;
} System_Health_t;

typedef struct {
    uint32_t timestamp;
    float pressure[12];
    float acc_x[3];
    float acc_y[3];
    float acc_z[3];
    float gyro_x[3];
    float gyro_y[3];
    float gyro_z[3];
    float current_force;
    uint8_t force_updated;
} MultiModal_State_t;

/* 采集任务是唯一写入者；队列会复制整帧，发送任务不会读到写了一半的数据。 */
typedef struct {
    uint32_t timestamp_ms;
    uint32_t sequence;
    uint16_t bmp_error_mask;
    uint8_t imu_error_mask;
    uint8_t reserved;
    uint32_t deadline_miss_count;
    uint32_t queue_overflow_count;
    uint32_t uart_dma_error_count;
    float pressure_pa[12];
    float accel_g[3][3];
    float gyro_dps[3][3];
} MultiModalFrame_t;

extern volatile System_Health_t sys_health;
extern volatile MultiModal_State_t sensor_data_pool;
extern osMessageQueueId_t sample_queue;

#endif /* __SYS_DEF_H */
