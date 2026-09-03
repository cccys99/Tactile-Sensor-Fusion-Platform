#include "task_tx.h"
#include "cmsis_os.h"
#include "main.h"
#include "sys_def.h"
#include <stddef.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

#define MMF_MAGIC          0x31464D4DUL /* bytes on the wire: "MMF1" */
#define MMF_PROTOCOL_V1    1U

/* 固定二进制帧，避免每 5 ms 对 30 个浮点数调用 sprintf() 的大量 CPU 开销。 */
#pragma pack(push, 1)
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t frame_size;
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
    uint16_t crc16;
} WireFrameV1_t;
#pragma pack(pop)

static WireFrameV1_t tx_wire_frame;

osThreadId_t TxTaskHandle;
const osThreadAttr_t TxTask_attributes = {
    .name = "TxTask",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};

void TxTask_Init(void)
{
    TxTaskHandle = osThreadNew(StartTxTask, NULL, &TxTask_attributes);
    if (TxTaskHandle == NULL) {
        Error_Handler();
    }
}

static uint16_t crc16_ccitt(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFFU;
    uint32_t i;
    for (i = 0U; i < length; ++i) {
        uint8_t bit;
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

void StartTxTask(void *argument)
{
    MultiModalFrame_t frame;
    uint32_t tx_flags;

    (void)argument;
    for (;;) {
        if (osMessageQueueGet(sample_queue, &frame, NULL, osWaitForever) != osOK) {
            continue;
        }

        tx_wire_frame.magic = MMF_MAGIC;
        tx_wire_frame.version = MMF_PROTOCOL_V1;
        tx_wire_frame.frame_size = sizeof(WireFrameV1_t);
        tx_wire_frame.timestamp_ms = frame.timestamp_ms;
        tx_wire_frame.sequence = frame.sequence;
        tx_wire_frame.bmp_error_mask = frame.bmp_error_mask;
        tx_wire_frame.imu_error_mask = frame.imu_error_mask;
        tx_wire_frame.reserved = 0U;
        tx_wire_frame.deadline_miss_count = frame.deadline_miss_count;
        tx_wire_frame.queue_overflow_count = frame.queue_overflow_count;
        tx_wire_frame.uart_dma_error_count = frame.uart_dma_error_count;
        memcpy(tx_wire_frame.pressure_pa, frame.pressure_pa, sizeof(frame.pressure_pa));
        memcpy(tx_wire_frame.accel_g, frame.accel_g, sizeof(frame.accel_g));
        memcpy(tx_wire_frame.gyro_dps, frame.gyro_dps, sizeof(frame.gyro_dps));
        tx_wire_frame.crc16 = crc16_ccitt((const uint8_t *)&tx_wire_frame,
                                          offsetof(WireFrameV1_t, crc16));

        /* 单一发送缓冲区是安全的：必须等 DMA 完成回调后才会写入下一帧。 */
        (void)osThreadFlagsClear(UART_TX_DONE_FLAG | UART_TX_ERROR_FLAG);
        if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&tx_wire_frame,
                                  sizeof(WireFrameV1_t)) == HAL_OK) {
            tx_flags = osThreadFlagsWait(UART_TX_DONE_FLAG | UART_TX_ERROR_FLAG,
                                         osFlagsWaitAny, UART_TX_TIMEOUT_MS);
            if (((tx_flags & osFlagsError) == 0U) &&
                ((tx_flags & UART_TX_DONE_FLAG) != 0U)) {
                HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_10);
                sys_health.tx_task_tick++;
            } else {
                /* DMA 回调丢失时退出等待，避免后续所有帧永久阻塞。 */
                (void)HAL_UART_AbortTransmit(&huart1);
                sys_health.uart_dma_error_count++;
            }
        } else {
            sys_health.uart_dma_error_count++;
        }
    }
}
