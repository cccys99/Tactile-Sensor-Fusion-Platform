#include "task_tx.h"
#include "cmsis_os.h"
#include "main.h"
#include "sys_def.h"
#include "bmp5.h"
#include <stdio.h>

extern UART_HandleTypeDef huart1; 

extern struct bmp5_sensor_data data_s1, data_s2, data_s3, data_s4, data_s5, data_s6, data_s7, data_s8, data_s9, data_s10, data_s11, data_s12;
extern float AccX_g, AccY_g, AccZ_g, GyroX_dps, GyroY_dps, GyroZ_dps;
extern float AccX_g2, AccY_g2, AccZ_g2, GyroX_dps2, GyroY_dps2, GyroZ_dps2;
extern float AccX_g3, AccY_g3, AccZ_g3, GyroX_dps3, GyroY_dps3, GyroZ_dps3;

// 足够大的缓冲区
static char tx_buffer[512]; 

osThreadId_t TxTaskHandle;
const osThreadAttr_t TxTask_attributes = {
  .name = "TxTask",
  .stack_size = 1024 * 4, 
  .priority = (osPriority_t) osPriorityNormal, 
};

void TxTask_Init(void) {
  TxTaskHandle = osThreadNew(StartTxTask, NULL, &TxTask_attributes);
}

void StartTxTask(void *argument) {
    uint32_t current_time;
    int len;
    
    for(;;) {
        // 等待来自 SensorTask 的数据准备就绪标志 (Flag: 0x01)
        osThreadFlagsWait(0x01, osFlagsWaitAny, osWaitForever);
        
        current_time = osKernelGetTickCount();
        
        // 格式化 31 个数据
        len = sprintf(tx_buffer, "%lu,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
               (unsigned long)current_time,
               data_s1.pressure, data_s2.pressure, data_s3.pressure, data_s4.pressure,
               AccX_g, AccY_g, AccZ_g, GyroX_dps, GyroY_dps, GyroZ_dps,
               data_s5.pressure, data_s6.pressure, data_s7.pressure, data_s8.pressure,
               AccX_g2, AccY_g2, AccZ_g2, GyroX_dps2, GyroY_dps2, GyroZ_dps2,
               data_s9.pressure, data_s10.pressure, data_s11.pressure, data_s12.pressure,
               AccX_g3, AccY_g3, AccZ_g3, GyroX_dps3, GyroY_dps3, GyroZ_dps3);
        
        // 使用 DMA 异步发送
        if (HAL_UART_Transmit_DMA(&huart1, (uint8_t*)tx_buffer, len) == HAL_OK) {
            // 发送成功启动后，进入阻塞状态，等待 DMA 发送完成中断的唤醒标志 (Flag: 0x02)
            // 这样 CPU 就能在这个空隙去执行其他任务
            osThreadFlagsWait(0x02, osFlagsWaitAny, osWaitForever);
            
            // DMA 发送完成后，翻转指示灯
            HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_10);
        }
        else {
            // 如果由于某种原因 DMA 启动失败（比如上一次还没发完，串口还是 BUSY 状态）
            // 我们主动丢弃这一帧，以保证系统的实时性，不进行阻塞死等
        }
        
        sys_health.tx_task_tick++;
    }
}
